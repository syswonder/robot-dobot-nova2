"""Deployment assets, with a reader for the existing tabletop calibration."""
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import finite_vector
from .wire import load_yaml


def path(name):
    return Path(os.environ["ROBONIX_PICK_CONFIG_ROOT"]) / name


def pose(frame, position, quaternion):
    return {"frame_id": frame, "position_m": list(position), "quaternion_xyzw": list(quaternion)}


def read_pose(value, frame):
    if value["frame_id"] != frame:
        raise ValueError(f"Expected pose in frame {frame}")
    xyz = finite_vector(value["position_m"], 3, "position_m")
    quat = finite_vector(value["quaternion_xyzw"], 4, "quaternion_xyzw")
    if abs(np.linalg.norm(quat) - 1) > 0.001:
        raise ValueError("quaternion_xyzw must have unit norm")
    return pose(frame, xyz.tolist(), quat.tolist())


def pose_at(value, *, xy=None, z=None):
    x, y, previous_z = value["position_m"]
    return pose(value["frame_id"], [*(xy if xy is not None else (x, y)), previous_z if z is None else z],
                value["quaternion_xyzw"])


def near(left, right, distance, angle):
    offset = np.linalg.norm(np.asarray(left["position_m"]) - right["position_m"])
    relative = Rotation.from_quat(left["quaternion_xyzw"]).inv() * Rotation.from_quat(right["quaternion_xyzw"])
    return offset <= distance and math.degrees(relative.magnitude()) <= angle


def downward(value, tolerance):
    z_axis = Rotation.from_quat(value["quaternion_xyzw"]).apply([0, 0, 1])
    return -z_axis[2] >= math.cos(math.radians(tolerance))


def bounded(number, lower, upper, field):
    if isinstance(number, bool) or not isinstance(number, (float, int)) or not lower <= number <= upper:
        raise ValueError(f"{field} must be in [{lower}, {upper}]")
    return number


class Workcell:
    def __init__(self, config):
        self.config = load_yaml(path(config["workcell_path"]))
        self.frame = self.config["frame_id"]
        calibration_bytes = path(self.config["calibration_path"]).read_bytes()
        self.calibration = json.loads(calibration_bytes)
        self.calibration_id = hashlib.sha256(calibration_bytes).hexdigest()
        cal = self.calibration
        frame_matches = (cal["frame_id"] == self.frame if "frame_id" in cal
                         else cal.get("frames") == {"user": 0, "tool": 0} and self.frame == "base")
        if cal.get("accepted") is not True or not frame_matches:
            raise ValueError("Expected an accepted planar calibration in the configured frame")
        if cal["units"]["robot"] != "mm" or cal["units"]["pixel"] != "px":
            raise ValueError("This calibration reader expects mm and px")
        self.grasp_z = bounded(cal["z_mm"], -2000, 2000, "z_mm") / 1000
        self.maximum_error = bounded(cal["max_error_mm"], 0, 1000, "max_error_mm") / 1000
        self.reference_yaw = float(finite_vector(cal["orientation_rxryrz_deg"], 3, "calibration orientation")[2])

        ready = json.loads(path(self.config["ready_pose_path"]).read_text())
        if "pose" in ready:
            self.ready = read_pose(ready["pose"], self.frame)
            self.ready_joints = finite_vector(ready["joints_rad"], len(ready["joints_rad"]), "taught joints").tolist()
        else:
            if ready["user"] != 0 or ready["tool"] != 0:
                raise ValueError("The taught pose must use User0/Tool0")
            xyz_euler = finite_vector(ready["pose_mm_deg"], 6, "taught pose")
            self.ready = pose(self.frame, (xyz_euler[:3] / 1000).tolist(),
                             Rotation.from_euler("xyz", xyz_euler[3:], degrees=True).as_quat().tolist())
            self.ready_joints = np.radians(finite_vector(ready["joints_deg"], 6, "taught joints")).tolist()
        if not self.ready_joints:
            raise ValueError("The taught pose needs arm joint positions")
        self.destinations = json.loads(path(self.config["place_locations_path"]).read_text())
        workspace = self.config["workspace_m"]
        self.lower = finite_vector(workspace["min"], 3, "workspace min")
        self.upper = finite_vector(workspace["max"], 3, "workspace max")
        if np.any(self.lower >= self.upper):
            raise ValueError("Invalid workspace bounds")
        self.validate_pose(self.ready)
        self.max_speed = bounded(self.config["maximum_speed_scale"], 0.01, 1, "maximum_speed_scale")
        self.timeout = bounded(self.config["motion_timeout_s"], 1, 300, "motion_timeout_s")
        self.distance = bounded(self.config["position_tolerance_m"], 0.0001, 0.008, "position tolerance")
        self.angle = bounded(self.config["orientation_tolerance_deg"], 0.1, 8, "orientation tolerance")

    def validate_pose(self, value):
        value = read_pose(value, self.frame)
        xyz = np.asarray(value["position_m"])
        if np.any(xyz < self.lower) or np.any(xyz > self.upper):
            raise ValueError(f"Pose outside the configured workspace: {xyz.tolist()} m")
        return value

    def named_pose(self, name):
        if name not in self.config["named_poses"]:
            raise ValueError(f"Unknown named pose: {name}")
        return self.ready

    def release_pose(self, name, current):
        if name not in self.destinations:
            raise ValueError(f"Unknown drop-off {name!r}. Configured names: {', '.join(self.destinations)}")
        target = self.destinations[name]
        xy = finite_vector(target["xy_mm"], 2, "location xy") / 1000
        offset = bounded(target["release_height_mm"], 0, 450, "release_height_mm") / 1000
        return self.validate_pose(pose_at(current, xy=xy.tolist(), z=self.grasp_z + offset))


class Profiles:
    def __init__(self, config, workcell):
        self.profiles = load_yaml(path(config["profiles_path"]))["profiles"]
        self.default = config["default_profile_id"]
        self.workcell = workcell
        self.get("")

    def get(self, profile_id):
        key = profile_id or self.default
        if key not in self.profiles:
            raise ValueError(f"Unknown grasp profile: {key}")
        profile = self.profiles[key]
        if profile["strategy"] != "planar_top" or profile["jaw_alignment_confirmed"] is not True:
            raise ValueError("Planar grasp requires a verified tool closing axis")
        for name, lower, upper in (
            ("approach_height_m", 0.02, 0.45), ("speed_scale", 0.01, self.workcell.max_speed),
            ("vertical_speed_scale", 0.01, self.workcell.max_speed), ("vertical_tolerance_deg", 0.1, 8),
            ("maximum_calibration_error_m", 0.0001, 0.05), ("observation_validity_s", 1, 180),
            ("gripper_timeout_s", 0.3, 30), ("jaw_axis_offset_deg", -360, 360)
        ):
            bounded(profile[name], lower, upper, name)
        if self.workcell.maximum_error > profile["maximum_calibration_error_m"]:
            raise ValueError("Calibration error exceeds the grasp profile limit")
        name = profile["observation_pose"]
        if name and self.workcell.named_pose(name)["position_m"][2] < self.hover_z(profile) - 1e-9:
            raise ValueError("Observation pose is lower than the approach height")
        return key, profile

    def hover_z(self, profile):
        return self.workcell.grasp_z + profile["approach_height_m"]
