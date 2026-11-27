"""Object detection and geometry-only grasp planning."""
import time
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import side_grasp_geometry, target_geometry
from .scene import Profiles, Workcell, bounded, path, pose, pose_at
from .vision import Camera, ColorDetector, VlmDetector, YoloDetector, validate_detection


class ObjectDetection:
    def __init__(self, config, client):
        self.workcell = Workcell(config)
        self.camera = Camera({"camera_max_frame_age_s": bounded(config["max_frame_age_s"], 0.1, 10, "max frame age")},
                             client)
        self.minimum = bounded(config["min_confidence"], 0, 1, "min_confidence")
        self.camera_id = config["camera_provider_id"]
        backend = config["backend"]
        if backend == "vlm":
            self.detector = VlmDetector(config)
        elif backend == "color":
            self.detector = ColorDetector(config)
        elif backend == "yolo":
            weights = config.get("yolo_model_path")
            if not weights:
                raise ValueError("YOLO-OBB model path is required")
            self.detector = YoloDetector({**config, "yolo_model_path": str(path(weights))})
        else:
            raise ValueError(f"Unknown detection backend: {backend}")

    def detect(self, request):
        if request.get("require_3d"):
            raise ValueError("MISSING_CAPABILITY: no RGB-D source in this deployment")
        earliest = request.get("not_before", 0)
        for attempt in range(10):
            frame = self.camera.capture(self.workcell.calibration)
            if frame["captured_at"] >= earliest:
                break
            time.sleep(0.12)
        else:
            raise ValueError("STALE_OBSERVATION: camera did not provide a new frame")
        detection = validate_detection(self.detector.detect(frame, request["object_description"]), frame, self.minimum)
        observation = {"observation_id": uuid4().hex, "frame_id": frame["frame_id"],
                       "camera_provider_id": self.camera_id, "camera_key": frame["camera_key"],
                       "calibration_id": self.workcell.calibration_id, "capture_stamp": frame["captured_at"],
                       "image_size": self.workcell.calibration["image_size"], "depth_valid": False}
        return {"observation": observation, "detection": detection}


class GraspPlanning:
    def __init__(self, config, client):
        self.workcell = Workcell(config)
        self.profiles = Profiles(config, self.workcell)

    def plan(self, request):
        key, profile = self.profiles.get(request["profile_id"])
        workcell = self.workcell
        obs, detection = request["observation"], request["detection"]
        cal = workcell.calibration
        if (obs["camera_key"] != cal["camera_key"] or obs["image_size"] != cal["image_size"]
                or obs["calibration_id"] != workcell.calibration_id):
            raise ValueError("CALIBRATION_MISMATCH: observation and planar calibration differ")
        valid_until = obs["capture_stamp"] + profile["observation_validity_s"]
        if time.time() > valid_until:
            raise ValueError("STALE_OBSERVATION: plan input has expired")
        args = (profile["jaw_axis_offset_deg"], workcell.reference_yaw)
        if detection["grasp_geometry"] == "side_pair":
            geometry = side_grasp_geometry(cal, np.asarray(detection["side_points_px"]), *args)
        else:
            geometry = target_geometry(cal, detection["top_corners_px"], *obs["image_size"], *args)
        quaternion = Rotation.from_euler("xyz", [180, 0, geometry["yaw_deg"]], degrees=True).as_quat().tolist()
        xyz = [*(value / 1000 for value in geometry["xy_mm"]), workcell.grasp_z]
        grasp = workcell.validate_pose(pose(workcell.frame, xyz, quaternion))
        above = workcell.validate_pose(pose_at(grasp, z=self.profiles.hover_z(profile)))
        candidate = {"candidate_id": uuid4().hex, "profile_id": key, "strategy": "planar_top",
                     "score": detection["confidence"], "grasp_pose": grasp,
                     "pregrasp_pose": above, "retreat_pose": above, "approach_direction": [0, 0, -1],
                     "path_constraints": {"approach": "linear", "retreat": "linear"},
                     "end_effector_action": {"kind": "gripper", "preparation": "open",
                                             "closing": "adaptive", "estimated_width_m": geometry["closing_width_mm"]/1000},
                     "valid_until": valid_until, "geometry": geometry,
                     "observation_id": obs["observation_id"], "calibration_id": workcell.calibration_id}
        return {"candidates": [candidate]}
