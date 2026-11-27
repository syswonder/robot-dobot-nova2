"""Exercise the default deployment through real Robonix, with fake hardware and VLM."""
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from uuid import uuid4

from grasp_fixtures import (FakeGripper, FakeRobot, ModelCamera, ROOT, ThreadingHTTPServer,
                         arm_call, camera_key, grpc, metadata, np, pilot_pb2, port,
                         robonix_contracts_pb2_grpc, yaml)


class TaughtPoseRobot(FakeRobot):
    def __init__(self):
        super().__init__("v3")
        self.taught_joints = self.joints.copy()
        self.taught_pose = self.pose.copy()

    def packet(self):
        # Give the recorded joint waypoint fixed forward kinematics in the fixture.
        if self.pending and time.monotonic() >= self.pending[0]:
            _, joint, target = self.pending
            if joint and target == self.taught_joints:
                self.ik_joints = target
                self.ik_pose = self.taught_pose
        return super().packet()


class PickModel(ModelCamera):
    agent_cap = "pick.pick_status"
    agent_args = {"operation_id": ""}

    def vision_result(self, request):
        prompt = request["messages"][0]["content"][0]["text"]
        if "'apple'" in prompt:
            return {"found": True, "label": "apple", "confidence": 0.96, "grasp_geometry": "side_pair",
                    "side_points_px": [[250, 250], [370, 250]]}
        return super().vision_result(request)


def skill_call(executor, action, **args):
    key = uuid4().hex
    leaf = pilot_pb2.RtdlNode(node_kind=2, op_id=action, description=f"Test pick {action}", call=pilot_pb2.CapabilityCall(
        call_id=key, provider_id="pick", contract_id=f"robonix/skill/pick/{action}", args_json=json.dumps(args)))
    plan = pilot_pb2.Plan(plan_id=key, session_id=key, round=1, root_index=0, nodes=[leaf])
    with grpc.insecure_channel(executor) as channel:
        stub = robonix_contracts_pb2_grpc.RobonixSystemExecutorExecuteStub(channel)
        for event in stub.Execute(plan, timeout=15):
            result = event.node_state.leaf_result
            if event.event_kind == 1 and result.call_id == key:
                assert result.success, (result.error, result.output)
                response = json.loads(result.output)
                assert response["ok"], response
                return json.loads(response["result_json"])
    raise RuntimeError(f"No response for {action}")


def wait_task(executor, key):
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        status = skill_call(executor, "status", operation_id=key)
        if status["state"] not in ("QUEUED", "RUNNING", "CANCELING"):
            return status
        time.sleep(0.15)
    raise RuntimeError(status)


def make_manifest(folder, robot, gripper, model):
    key = camera_key(metadata({"color_width": 800, "color_height": 600}))
    files = {
        "ready": {"user": 0, "tool": 0, "joints_deg": robot.joints.copy(), "pose_mm_deg": robot.pose.copy()},
        "place": {"白盒子": {"xy_mm": [190, -260], "release_height_mm": 150}},
        "calibration": {"accepted": True, "frames": {"user": 0, "tool": 0}, "units": {"robot": "mm", "pixel": "px"},
                        "camera_key": key, "image_size": [800, 600], "max_error_mm": 0.5, "z_mm": 100,
                        "pixel_to_xy": [[.1, 0, 140], [0, .1, -300], [0, 0, 1]],
                        "valid_pixel_polygon": [[0, 0], [799, 0], [799, 599], [0, 599]],
                        "orientation_rxryrz_deg": [180, 0, 90]},
    }
    for name, value in files.items():
        (folder / f"{name}.json").write_text(json.dumps(value))
    workcell = yaml.safe_load((ROOT / "config/manipulation/workcell.yaml").read_text())
    workcell.update(calibration_path=str(folder / "calibration.json"), ready_pose_path=str(folder / "ready.json"),
                    place_locations_path=str(folder / "place.json"),
                    workspace_m={"min": [0.1, -0.4, 0.08], "max": [0.4, 0.1, 0.7]})
    workcell_path = folder / "workcell.yaml"
    workcell_path.write_text(yaml.safe_dump(workcell))
    manifest = yaml.safe_load((ROOT / "robonix_manifest.yaml").read_text())
    for component in manifest["system"].values():
        component["listen"] = f"127.0.0.1:{port()}"
    endpoint = f"http://127.0.0.1:{model.server_port}/v1"
    manifest["system"]["pilot"]["vlm"] = {"upstream": endpoint, "api_key": "local-only",
                                          "model": "local-test-model", "api_format": "openai"}
    manifest["system"]["liaison"]["pilot_endpoint"] = manifest["system"]["pilot"]["listen"]
    manifest["system"]["soma"]["robot_yaml"] = str(ROOT / "soma.yaml")
    for item in manifest["service"] + manifest["skill"]:
        item["path"] = str(ROOT / item["path"])
        item["config"]["workcell_path"] = str(workcell_path)
    manifest["skill"][0]["config"]["task_state_path"] = str(folder / "operations.json")
    manifest["service"][0]["config"].update(vlm_base_url=endpoint, vlm_api_key="local-only", vlm_model="local-test-model")
    for item, fixture in zip(manifest["primitive"][:2], (robot, gripper)):
        item["path"] = str(ROOT / item["path"])
        item["config"] = fixture.config | {"pick_trial": item["config"]["pick_trial"]}
    source = ROOT / "primitives/orbbec_camera"
    camera = folder / "camera"
    camera.mkdir()
    shutil.copytree(source / "capabilities", camera / "capabilities")
    shutil.copyfile(source / "config.spec", camera / "config.spec")
    metadata_file = yaml.safe_load((source / "package_manifest.yaml").read_text())
    metadata_file.update(build="true", start=f"{sys.executable} {ROOT / 'tests/fake_camera_provider.py'}")
    (camera / "package_manifest.yaml").write_text(yaml.safe_dump(metadata_file))
    manifest["primitive"][2].update(path=str(camera), config={"color_width": 800, "color_height": 600,
                                     "expected_camera_key": key, "startup_timeout_s": 5.0})
    file = folder / "robonix_manifest.yaml"
    file.write_text(yaml.safe_dump(manifest))
    return file, manifest


def main():
    artifacts = ROOT / ".artifacts"
    artifacts.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix="pick-smoke-", dir=artifacts))
    print(f"Test logs: {folder}", flush=True)
    robot = TaughtPoseRobot()
    gripper = FakeGripper(adaptive_holding_status=3)
    gripper.config["adaptive_status_scheme"] = "three_is_holding"
    model = ThreadingHTTPServer(("127.0.0.1", 0), PickModel)
    threading.Thread(target=model.serve_forever, daemon=True).start()
    boot = None
    try:
        file, manifest = make_manifest(folder, robot, gripper, model)
        source = ROOT / "primitives/orbbec_camera"
        env = {**os.environ, "PYTHONPATH": os.pathsep.join(str(source / part) for part in (
            ".", "rbnx-build/codegen/proto_gen", "rbnx-build/codegen/robonix_mcp_types"))}
        log_path = folder / "boot.log"
        with log_path.open("wb") as log:
            boot = subprocess.Popen(["rbnx", "boot", "-f", str(file), "--no-update-check", "-v"],
                                    cwd=folder, env=env, stdout=log, stderr=log)
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline and "all components up" not in log_path.read_text(errors="replace"):
            assert boot.poll() is None, "Deployment exited"
            time.sleep(0.2)
        assert "all components up" in log_path.read_text(errors="replace"), "Deployment startup timed out"
        executor = manifest["system"]["executor"]["listen"]
        assert skill_call(executor, "status", operation_id="")["state"] == "IDLE"
        params = {"object_description": "green block", "profile_id": ""}
        op = skill_call(executor, "pick", request_id="disabled", **params)
        status = wait_task(executor, op["operation_id"])
        assert status["state"] == "FAILED" and not gripper.writes, status
        assert "DEVICE_NOT_READY" in status["error"]["message"], status
        arm_call("enable", {}, executor)
        op = skill_call(executor, "pick", request_id="pick-1", **params)
        replay = skill_call(executor, "pick", request_id="pick-1", **params)
        assert replay["operation_id"] == op["operation_id"]
        status = wait_task(executor, op["operation_id"])
        assert status["state"] == "SUCCEEDED" and status["result"]["holding"] == "CONFIRMED", status
        assert status["check_level"] == "endpoint_only" and np.isclose(robot.pose[2], 300), status
        writes = len(gripper.writes)
        low = {**status["result"]["final_pose"], "position_m": [0.19, -0.26, 0.09]}
        op = skill_call(executor, "place", request_id="low-drop", destination="", profile_id="",
                        pose_json=json.dumps(low))
        status = wait_task(executor, op["operation_id"])
        assert status["state"] == "FAILED" and status["error"]["code"] == "PATH_UNREACHABLE", status
        assert len(gripper.writes) == writes and np.isclose(robot.pose[2], 300)
        op = skill_call(executor, "place", request_id="place-1", destination="白盒子", profile_id="", pose_json="")
        status = wait_task(executor, op["operation_id"])
        assert status["state"] == "SUCCEEDED" and status["result"]["released"], status
        assert np.allclose(robot.pose[:3], [190, -260, 250]), robot.pose
        op = skill_call(executor, "home", request_id="home-1", pose_name="")
        status = wait_task(executor, op["operation_id"])
        assert status["state"] == "SUCCEEDED", status
        # Cancel a physical approach while it is still running, with no new closing command.
        robot.duration = 1.8
        motion_count = len(robot.commands)
        close_count = sum(value == [300, 1] for addr, value in gripper.writes if addr == 10)
        op = skill_call(executor, "pick", request_id="cancel-1", **params)
        key = op["operation_id"]
        until = time.monotonic() + 12
        while time.monotonic() < until and robot.mode != 7:
            time.sleep(0.015)
        assert robot.mode == 7, robot.commands[motion_count:]
        assert skill_call(executor, "cancel", operation_id=key)["state"] == "CANCELING"
        status = wait_task(executor, key)
        assert status["state"] == "CANCELED" and robot.mode == 5, status
        assert any(cmd.startswith(("ResetRobot", "Stop")) for cmd in robot.commands[motion_count:])
        assert sum(value == [300, 1] for addr, value in gripper.writes if addr == 10) == close_count

        robot.duration = 0.35
        op = skill_call(executor, "pick", request_id="apple-1", object_description="apple", profile_id="")
        status = wait_task(executor, op["operation_id"])
        assert status["state"] == "SUCCEEDED" and status["result"]["holding"] == "CONFIRMED", status
        assert np.allclose(robot.pose[:3], [171, -275, 300]), robot.pose

        task = pilot_pb2.Task(task_id=uuid4().hex, session_id=uuid4().hex, source=0,
                             text="Show the latest pick status.", context_json='{"user_id":"pick-smoke","modality":"text"}',
                             timestamp_ms=int(time.time()*1000))
        with grpc.insecure_channel(manifest["system"]["liaison"]["listen"]) as channel:
            stub = robonix_contracts_pb2_grpc.RobonixSystemLiaisonSubmitStub(channel)
            seen = False
            for event in stub.SubmitTask(task, timeout=35):
                leaf = event.node_state.leaf_result
                if leaf.contract_id == "robonix/skill/pick/status":
                    assert leaf.success and json.loads(leaf.output)["ok"], leaf
                    seen = True
            assert seen, "Chat did not reach the new pick skill"
        print("PASS: disabled precheck, idempotent pick, block and apple VLM, holding, low-release rejection, "
              "placement, home, cancel, Chat")
    finally:
        if boot and boot.poll() is None:
            boot.send_signal(signal.SIGINT)
            try:
                boot.wait(timeout=15)
            except subprocess.TimeoutExpired:
                boot.kill()
                boot.wait()
        model.shutdown()
        model.server_close()
        robot.close()
        gripper.close()


if __name__ == "__main__":
    main()
