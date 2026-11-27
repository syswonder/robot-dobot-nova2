"""SI-unit adapter for the native-motion trial contracts."""
import math

from .controller import quaternion_to_euler, vector


class PickArm:
    def __init__(self, controller):
        self.controller = controller

    def state(self):
        state = self.controller.state()
        pose = {"frame_id": "base", "position_m": [n / 1000 for n in state["pose_mm_deg"][:3]],
                "quaternion_xyzw": state["quaternion_xyzw"]}
        stationary = max(map(abs, state["joint_velocity_deg_s"])) <= 0.5 and not state["running"]
        faults = [key for key in ("error", "collision", "paused", "fault", "dashboard_errors") if state[key]]
        if state["feedback_user"] != 0 or state["feedback_tool"] != 0:
            faults.append("unexpected controller frame")
        return {"pose": pose, "stationary": stationary, "enabled": state["enabled"],
                "ready": state["mode"] == 5 and stationary and not faults,
                "faults": faults, "feedback_age_s": state["feedback_age_s"],
                "joints_rad": [math.radians(n) for n in state["joints_deg"]]}

    @staticmethod
    def capabilities():
        return {"native_joint_move": True, "native_pose_move": True, "native_linear_move": True,
                "execute_trajectory": False, "stop": True, "frame_id": "base"}

    @staticmethod
    def parse_pose(pose):
        if pose["frame_id"] != "base":
            raise ValueError("Expected the base frame (controller User0/Tool0)")
        position = [n * 1000 for n in vector(pose["position_m"], 3, "position_m")]
        return position + quaternion_to_euler(pose["quaternion_xyzw"])

    @staticmethod
    def speed(payload):
        scale = payload["speed_scale"]
        if isinstance(scale, bool) or not math.isfinite(scale) or not 0.01 <= scale <= 1:
            raise ValueError("speed_scale must be in [0.01, 1]")
        return round(scale * 100)

    def check_pose(self, payload):
        angles = self.controller.inverse_kinematics(self.parse_pose(payload["pose"]))["joints_deg"]
        return {"joints_rad": [math.radians(n) for n in angles]}

    def move_pose(self, payload):
        path = {"free": "MovJ", "linear": "MovL"}[payload["path"]]
        return self.controller.move_pose(self.parse_pose(payload["pose"]), path, self.speed(payload))

    def move_joints(self, payload):
        angles = [math.degrees(n) for n in vector(payload["joints_rad"], 6, "joints_rad")]
        return self.controller.move_joints(angles, self.speed(payload))

    def status(self, payload):
        return self.controller.motion_status(payload["operation_id"])

    def stop(self):
        return self.controller.stop()
