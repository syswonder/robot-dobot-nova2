"""Asynchronous pick, place, and home for the planar gripper profile."""
from collections import OrderedDict
from copy import deepcopy
import json
import threading
import time
from uuid import uuid4

from .scene import Profiles, Workcell, downward, near, path, pose_at

ACTIVE = {"QUEUED", "RUNNING", "CANCELING"}


class Canceled(Exception):
    pass


class OutcomeUnknown(Exception):
    pass


class PickTasks:
    def __init__(self, config, client):
        self.client = client
        self.workcell = Workcell(config)
        self.profiles = Profiles(config, self.workcell)
        self.file = path(config["task_state_path"])
        self.file.parent.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.operations = OrderedDict()
        self.carrying = None
        self.worker = None
        if self.file.exists():
            data = json.loads(self.file.read_text())
            self.operations.update((op["operation_id"], op) for op in data["operations"])
            self.carrying = data["carrying"]
            for op in self.operations.values():
                if op["state"] in ACTIVE:
                    op.update(state="OUTCOME_UNKNOWN", error={"code": "PROVIDER_RESTART",
                              "message": "Check live arm and gripper state before creating a new operation"})
                    self.carrying = None
        self._save()

    def _save(self):
        temp = self.file.with_suffix(".tmp")
        temp.write_text(json.dumps({"operations": list(self.operations.values()), "carrying": self.carrying},
                                   ensure_ascii=False, allow_nan=False))
        temp.replace(self.file)

    def _update(self, op, **fields):
        with self.lock:
            op.update(fields, updated_at=time.time())
            self._save()

    def status(self, operation_id):
        with self.lock:
            key = operation_id or next(reversed(self.operations), "")
            if not key:
                return {"state": "IDLE", "carrying": self.carrying}
            op = self.operations.get(key)
            if op is None:
                return {"operation_id": key, "state": "OUTCOME_UNKNOWN", "error": {"code": "UNKNOWN_OPERATION"}}
            return deepcopy(op)

    def cancel(self, operation_id):
        with self.lock:
            status = self.status(operation_id)
            if status["state"] in ACTIVE:
                op = self.operations[status["operation_id"]]
                self._update(op, state="CANCELING")
            return self.status(operation_id)

    def shutdown(self):
        self.cancel("")
        if self.worker and self.worker.is_alive():
            self.worker.join(timeout=4)

    def submit(self, kind, request_id, params):
        if len(request_id) > 128:
            raise ValueError("request_id must be at most 128 characters")
        with self.lock:
            for previous in reversed(self.operations.values()):
                if request_id and previous["request_id"] == request_id:
                    if previous["kind"] != kind or previous["params"] != params:
                        raise ValueError("REQUEST_ID_CONFLICT")
                    return {"accepted": True, **deepcopy(previous)}
            if self.worker and self.worker.is_alive():
                raise ValueError("BUSY: an operation is already running")
            key = uuid4().hex
            op = {"operation_id": key, "request_id": request_id, "kind": kind, "params": params,
                  "state": "QUEUED", "stage": "PRECHECK", "motion_operation_id": "", "updated_at": time.time()}
            self.operations[key] = op
            self._save()
            self.worker = threading.Thread(target=self._run, args=(op,), daemon=True)
            self.worker.start()
            return {"accepted": True, **deepcopy(op)}

    def _check_cancel(self, op):
        if op["state"] == "CANCELING":
            raise Canceled()

    def _stage(self, op, value):
        with self.lock:
            self._check_cancel(op)
            self._update(op, stage=value)

    def _run(self, op):
        try:
            with self.lock:
                self._check_cancel(op)
                self._update(op, state="RUNNING")
            result = getattr(self, f"_{op['kind']}")(op, **op["params"])
            with self.lock:
                self._check_cancel(op)
                self._update(op, state="SUCCEEDED", stage="COMPLETE", result=result)
        except Canceled:
            self._update(op, state="CANCELED")
        except OutcomeUnknown as error:
            self._update(op, state="OUTCOME_UNKNOWN", error={"code": "OUTCOME_UNKNOWN", "message": str(error)})
        except Exception as error:
            message = str(error)
            code = message.partition(":")[0]
            self._update(op, state="FAILED", error={"code": code if code.isupper() else "TASK_FAILED",
                                                   "message": message})

    def _arm_ready(self):
        state = self.client.call("motion", "inspect")
        if not state["available"]:
            raise ValueError("MISSING_CAPABILITY: motion backend is unavailable")
        if not state["ready"] or not state["enabled"]:
            raise ValueError(f"DEVICE_NOT_READY: enable the arm and verify stationary feedback {state['faults']}")
        return state["pose"]

    def _gripper_state(self):
        state = self.client.call("gripper", "state")
        if state["faults"]:
            raise ValueError(f"DEVICE_FAULT: gripper feedback reports {state['faults']}")
        return state

    def _require_gripper(self):
        tool = self.client.call("gripper", "tool_info")
        if tool["kind"] != "gripper" or not all(tool.get(key) for key in
                                                ("standard_open", "adaptive_close", "holding_feedback")):
            raise ValueError("MISSING_CAPABILITY: profile requires adaptive closure and measured hold feedback")
        return self._gripper_state()

    def _verify_hold(self):
        state = self._gripper_state()
        if not state["holding"] or state["moving"]:
            self.carrying = None
            raise ValueError("HOLD_NOT_CONFIRMED: gripper no longer confirms a stable hold")
        return state

    def _check_poses(self, *poses):
        return self.client.exchange("motion", "plan_motion", {"poses": poses})["check_level"]

    def _stop_arm(self):
        try:
            if self.client.call("motion", "stop")["stopped"]:
                return
        except Exception as error:
            raise OutcomeUnknown(f"STOP_UNCONFIRMED: {error}") from error
        raise OutcomeUnknown("STOP_UNCONFIRMED: verify the physical arm")

    def _move(self, op, stage, target, speed, *, path_type="linear", name="", holding=False):
        self._stage(op, stage)
        if holding:
            self._verify_hold()
        method = "move_to_named" if name else "move_to_pose"
        payload = {"speed_scale": speed, "pose_name": name} if name else {
            "speed_scale": speed, "pose": target, "path": path_type,
        }
        with self.lock:
            self._check_cancel(op)
            # The task remains cancelable while the driver acknowledges the command.
            self._update(op, motion_operation_id="")
        try:
            response = self.client.exchange("motion", method, payload)
            key = response["operation_id"]
            self._update(op, motion_operation_id=key)
            deadline = time.monotonic() + self.workcell.timeout
            while time.monotonic() < deadline:
                self._check_cancel(op)
                result = self.client.exchange("motion", "status", {"operation_id": key})
                if result["state"] == "SUCCEEDED":
                    self._check_cancel(op)
                    return result["pose"]
                if result["state"] not in ("PENDING", "RUNNING"):
                    raise RuntimeError(f"{result['state']}: {result['message']}")
                if holding:
                    self._verify_hold()
                time.sleep(0.12)
            raise RuntimeError("Motion completion timed out")
        except Exception:
            self._stop_arm()
            raise

    def _jaw(self, op, stage, *, holding, timeout):
        self._stage(op, stage)
        method = {"PRESHAPE": "prepare", "CLOSE": "close_on_object", "RELEASE": "release_object"}[stage]
        with self.lock:
            self._check_cancel(op)
            if stage == "RELEASE":
                self.carrying = None
                self._save()
        try:
            self.client.call("gripper", method)
            deadline = time.monotonic() + timeout
            stable = 0
            while time.monotonic() < deadline:
                state = self._gripper_state()
                if not state["moving"] and state["holding"] is holding:
                    stable += 1
                    if stable >= 3:
                        return {"holding": holding, "source": "gripper_state",
                                "sampled_at_unix_s": state["sampled_at_unix_s"]}
                else:
                    stable = 0
                time.sleep(0.12)
        except Exception as error:
            raise OutcomeUnknown(f"Gripper command {method} was issued and its final outcome requires inspection: {error}") from error
        code = "HOLD_NOT_CONFIRMED" if holding else "RELEASE_NOT_CONFIRMED"
        if state["moving"] or op["state"] == "CANCELING":
            raise OutcomeUnknown(f"{code}: gripper command may still be active")
        raise ValueError(f"{code}: feedback did not confirm {method}")

    def _go_named(self, op, stage, current, name, profile):
        target = self.workcell.named_pose(name)
        if near(current, target, self.workcell.distance, self.workcell.angle):
            return current
        hover = self.profiles.hover_z(profile)
        if current["position_m"][2] < hover - self.workcell.distance:
            if not downward(current, profile["vertical_tolerance_deg"]):
                raise ValueError("DEVICE_NOT_READY: low TCP is tilted; clear the workcell before continuing")
            raised = pose_at(current, z=hover)
            self._check_poses(raised, target)
            self._move(op, "CLEARANCE", raised, profile["vertical_speed_scale"], holding=bool(self.carrying))
        return self._move(op, stage, target, profile["speed_scale"], name=name, holding=bool(self.carrying))

    def _pick(self, op, object_description, profile_id):
        key, profile = self.profiles.get(profile_id)
        current = self._arm_ready()
        gripper = self._require_gripper()
        if gripper["holding"] or gripper["moving"]:
            raise ValueError("DEVICE_NOT_READY: gripper occupied or still moving")
        self.carrying = None
        self._stage(op, "OBSERVE")
        if profile["observation_pose"]:
            self._go_named(op, "OBSERVE", current, profile["observation_pose"], profile)
        self._stage(op, "DETECT")
        detected = self.client.exchange("detector", "detect", {"object_description": object_description,
                                        "not_before": time.time(), "require_3d": False})
        self._stage(op, "PLAN")
        request = {**detected, "profile_id": key}
        candidate = self.client.exchange("planner", "plan", request)["candidates"][0]
        above, grasp, retreat = (candidate[k] for k in ("pregrasp_pose", "grasp_pose", "retreat_pose"))
        if candidate["calibration_id"] != self.workcell.calibration_id:
            raise ValueError("CALIBRATION_MISMATCH: skill and planner are using different calibration files")
        level = self._check_poses(above, grasp, retreat)
        self._update(op, candidate_id=candidate["candidate_id"], calibration_id=candidate["calibration_id"],
                     observation_id=candidate["observation_id"], check_level=level)
        self._jaw(op, "PRESHAPE", holding=False, timeout=profile["gripper_timeout_s"])
        self._move(op, "PREGRASP", above, profile["speed_scale"], path_type="free")
        if time.time() > candidate["valid_until"]:
            raise ValueError("STALE_OBSERVATION: target plan expired before descent")
        self._move(op, "APPROACH", grasp, profile["vertical_speed_scale"])
        evidence = self._jaw(op, "CLOSE", holding=True, timeout=profile["gripper_timeout_s"])
        final = self._move(op, "RETREAT", retreat, profile["vertical_speed_scale"], holding=True)
        self._verify_hold()
        self.carrying = {"object_description": object_description, "pick_operation_id": op["operation_id"]}
        return {"holding": "CONFIRMED", "evidence": evidence, "final_pose": final}

    def _place(self, op, destination, profile_id, pose_json):
        _, profile = self.profiles.get(profile_id)
        current = self._arm_ready()
        if not self.carrying:
            raise ValueError("HOLD_NOT_CONFIRMED: place requires an object from a successful pick")
        self._require_gripper()
        self._verify_hold()
        if not downward(current, profile["vertical_tolerance_deg"]):
            raise ValueError("PATH_UNREACHABLE: carried object requires a vertical tool for this profile")
        release = self.workcell.validate_pose(json.loads(pose_json)) if pose_json else self.workcell.release_pose(destination, current)
        if release["position_m"][2] < self.workcell.grasp_z:
            raise ValueError("PATH_UNREACHABLE: release pose is below the taught grasp height")
        if not downward(release, profile["vertical_tolerance_deg"]):
            raise ValueError("PATH_UNREACHABLE: release pose must keep the tool vertical")
        height = max(self.profiles.hover_z(profile), release["position_m"][2], current["position_m"][2])
        raised, transit = pose_at(current, z=height), pose_at(release, z=height)
        level = self._check_poses(raised, transit, release)
        self._update(op, check_level=level)
        for stage, target in (("LIFT", raised), ("TRANSFER", transit), ("DESCEND_TO_RELEASE", release)):
            if not near(current, target, self.workcell.distance, self.workcell.angle):
                speed = profile["speed_scale"] if stage == "TRANSFER" else profile["vertical_speed_scale"]
                current = self._move(op, stage, target, speed, holding=True)
        self._verify_hold()
        evidence = self._jaw(op, "RELEASE", holding=False, timeout=profile["gripper_timeout_s"])
        if profile["release_retreat"] and not near(current, transit, self.workcell.distance, self.workcell.angle):
            current = self._move(op, "RETREAT", transit, profile["vertical_speed_scale"])
        return {"released": True, "destination": destination, "evidence": evidence, "final_pose": current}

    def _home(self, op, pose_name):
        _, profile = self.profiles.get("")
        current = self._arm_ready()
        jaw = self._gripper_state()
        if jaw["moving"] or (jaw["holding"] and (not profile["allow_home_with_object"] or not self.carrying)):
            raise ValueError("DEVICE_NOT_READY: home requires a stationary gripper and a permitted load state")
        if self.carrying:
            self._verify_hold()
        final = self._go_named(op, "HOME", current, pose_name or "home", profile)
        return {"final_pose": final, "holding": jaw["holding"]}
