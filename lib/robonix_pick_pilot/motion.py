"""Manipulation service for the controller-native trial backend."""
from collections import OrderedDict
import threading

import numpy as np

from .geometry import finite_vector
from .scene import Workcell, bounded, near


class Manipulation:
    def __init__(self, config, client):
        self.workcell = Workcell(config)
        self.client = client
        self.targets = OrderedDict()
        self.lock = threading.RLock()

    def inspect(self):
        state = self.client.call("arm", "state")
        capabilities = self.client.call("arm", "arm_capabilities")
        backend = self.workcell.config["motion_backend"]
        available = (backend == "native_pose" and self.workcell.config.get("allow_native_pose") is True
                     and all(capabilities.get(name) for name in ("native_pose_move", "native_linear_move", "stop"))
                     and capabilities["frame_id"] == self.workcell.frame)
        return {**state, "motion_backend": backend, "available": available,
                "check_level": "endpoint_only" if available else "unavailable"}

    def _require_ready(self):
        state = self.inspect()
        if not state["available"]:
            raise ValueError("MISSING_CAPABILITY: configured motion backend is unavailable")
        if not state["enabled"] or not state["ready"]:
            raise ValueError(f"DEVICE_NOT_READY: enabled={state['enabled']}, faults={state['faults']}")
        return state

    def _check_pose(self, value):
        value = self.workcell.validate_pose(value)
        self.client.exchange("arm", "check_pose", {"pose": value})
        return value

    def plan_motion(self, request):
        self._require_ready()
        if not 1 <= len(request["poses"]) <= 10:
            raise ValueError("Expected one to ten poses")
        for value in request["poses"]:
            self._check_pose(value)
        return {"check_level": "endpoint_only", "poses_checked": len(request["poses"])}

    def _start(self, method, payload, target):
        bounded(payload["speed_scale"], 0.01, self.workcell.max_speed, "speed_scale")
        response = self.client.exchange("arm", method, payload)
        operation_id = response["run_id"]
        self.targets[operation_id] = target
        if len(self.targets) > 128:
            self.targets.popitem(last=False)
        return {"operation_id": operation_id, "state": response["state"], "check_level": "endpoint_only"}

    def move_to_pose(self, request):
        with self.lock:
            state = self._require_ready()
            path = request["path"]
            if path not in ("free", "linear"):
                raise ValueError("Unknown path type")
            if path == "linear":
                self.workcell.validate_pose(state["pose"])
            target = self._check_pose(request["pose"])
            payload = {"pose": target, "path": path, "speed_scale": request["speed_scale"]}
            return self._start("native_move_pose", payload, {"pose": target})

    def move_to_joints(self, request):
        with self.lock:
            current = self._require_ready()
            joints = finite_vector(request["joints_rad"], len(current["joints_rad"]), "joints_rad").tolist()
            return self._start("native_move_joints", {"joints_rad": joints, "speed_scale": request["speed_scale"]},
                               {"joints_rad": joints})

    def move_to_named(self, request):
        with self.lock:
            self._require_ready()
            pose = self.workcell.named_pose(request["pose_name"])
            payload = {"joints_rad": self.workcell.ready_joints, "speed_scale": request["speed_scale"]}
            return self._start("native_move_joints", payload, {"pose": pose})

    def status(self, request):
        key = request["operation_id"]
        with self.lock:
            target = self.targets.get(key)
        if target is None:
            return {"operation_id": key, "state": "OUTCOME_UNKNOWN", "message": "Motion ID unavailable"}
        raw = self.client.exchange("arm", "native_motion_status", {"operation_id": key})
        state = {"UNKNOWN": "OUTCOME_UNKNOWN", "NOT_FOUND": "OUTCOME_UNKNOWN"}.get(raw["state"], raw["state"])
        result = {"operation_id": key, "state": state, "message": raw.get("message", "")}
        if state != "SUCCEEDED":
            return result
        measured = self.client.call("arm", "state")
        result["pose"] = measured["pose"]
        if "pose" in target:
            matched = near(measured["pose"], target["pose"], self.workcell.distance, self.workcell.angle)
        else:
            matched = max(abs(np.asarray(measured["joints_rad"]) - target["joints_rad"])) <= np.radians(0.5)
        if not (matched and measured["stationary"] and measured["ready"]):
            result.update(state="FAILED", message="Arrival failed the measured pose or idle check")
        return result

    def stop(self):
        with self.lock:
            result = self.client.call("arm", "stop_motion")
            actual = self.client.call("arm", "state")
            return {"stopped": bool(result["stopped"] and actual["stationary"]), "pose": actual["pose"]}

    def cancel(self, request):
        with self.lock:
            status = self.status(request)
            if status["state"] in ("PENDING", "RUNNING"):
                self.stop()
                return self.status(request)
            return status
