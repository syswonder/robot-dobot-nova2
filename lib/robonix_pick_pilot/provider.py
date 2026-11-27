"""Robonix lifecycle and MCP transport for the three services and pick skill."""
import importlib
import json
from pathlib import Path
import sys

from robonix_api import Err, Ok, Service, Skill

from .motion import Manipulation
from .planning import GraspPlanning, ObjectDetection
from .tasks import PickTasks
from .wire import AtlasClient, PREFIX, respond


COMPONENTS = {
    "object_detect": (ObjectDetection, PREFIX["detector"], {"camera": "camera_provider_id"}),
    "grasp_planning": (GraspPlanning, PREFIX["planner"], {}),
    "manipulation": (Manipulation, PREFIX["motion"], {"arm": "arm_provider_id"}),
    "pick": (PickTasks, "robonix/skill/pick", {
        "detector": "object_detect_provider_id", "planner": "grasp_planning_provider_id",
        "motion": "manipulation_provider_id", "gripper": "end_effector_provider_id",
    }),
}


SKILL_TOOLS = {
    "pick": ("Pick", "Start a physical pick, then lift vertically and keep holding. "
             "Provide object_description and a unique request_id. Use an empty profile_id for the default. "
             "Save operation_id and poll this skill's status until SUCCEEDED with CONFIRMED holding before any place."),
    "place": ("Place", "Place the object held from a successful pick. Use the exact configured destination name "
              "or an explicit base-frame SI pose_json when the user specifies coordinates. Set the unused field to "
              "an empty string. Use a unique request_id and a blank profile_id for default. Poll status to completion."),
    "home": ("Home", "Move to the taught initial pose. Use a unique request_id and pose_name home or a blank pose_name. "
             "Poll status to completion. No automatic gripper action."),
    "status": ("Operation", "Read the asynchronous pick, place or home result. An empty operation_id selects the latest. "
               "QUEUED, RUNNING and CANCELING are pending. Use SUCCEEDED and the measured result to report success."),
    "cancel": ("Operation", "Cancel the running task by operation_id, or pass an empty string for the latest task. "
               "Poll status. The arm is stopped during active motion, and already-issued jaw actions may finish."),
}

SERVICE_TOOLS = {
    "object_detect": {"detect": "Exchange"},
    "grasp_planning": {"plan": "Exchange"},
    "manipulation": {
        "inspect": "Empty", "plan_motion": "Exchange", "move_to_pose": "Exchange",
        "move_to_joints": "Exchange", "move_to_named": "Exchange", "status": "Exchange",
        "stop": "Empty", "cancel": "Exchange",
    },
}


def invoke_skill(component, tool, request):
    if tool in ("status", "cancel"):
        return getattr(component, tool)(request.operation_id)
    values = request.to_dict()
    request_id = values.pop("request_id").strip()
    if not request_id:
        raise ValueError("request_id is required for pick, place and home")
    if tool == "pick" and not 1 <= len(request.object_description.strip()) <= 200:
        raise ValueError("object_description must have 1 to 200 characters")
    if tool == "place" and bool(request.destination) == bool(request.pose_json):
        raise ValueError("Provide exactly one destination name or pose_json")
    return component.submit(tool, request_id, values)


def create_provider(role, root):
    component_class, namespace, config_keys = COMPONENTS[role]
    provider_class = Skill if role == "pick" else Service
    provider = provider_class(id=role, namespace=namespace, pkg_root=root)
    component = None

    @provider.on_init
    def initialize(config):
        nonlocal component
        try:
            bindings = {group: config[key] for group, key in config_keys.items()}
            component = component_class(config, AtlasClient(provider, bindings))
            return Ok()
        except Exception as error:
            return Err(str(error))

    @provider.on_activate
    def activate():
        return Ok() if component else Err("Provider must be initialized")

    @provider.on_shutdown
    @provider.on_deactivate
    def shutdown():
        if role == "pick" and component:
            component.shutdown()
        return Ok()

    def dispatch(tool, request):
        if component is None:
            raise RuntimeError("Provider must be initialized")
        if role == "pick":
            return invoke_skill(component, tool, request)
        handler = getattr(component, tool)
        if hasattr(request, "request_json"):
            return handler(json.loads(request.request_json))
        return handler()

    types = importlib.import_module("pick_pilot_mcp")

    def register(tool, message, description):
        response = getattr(types, f"{message}_Response")

        async def handler(request):
            return await respond(response, dispatch, tool, request)

        handler.__name__ = tool
        handler.__annotations__ = {"request": getattr(types, f"{message}_Request"), "return": response}
        provider.mcp(f"{namespace}/{tool}", description=description)(handler)

    if role == "pick":
        for tool, (message, description) in SKILL_TOOLS.items():
            register(tool, message, description)
    else:
        for tool, message in SERVICE_TOOLS[role].items():
            register(tool, message, "")
    return provider


if __name__ == "__main__":
    create_provider(sys.argv[1], Path(sys.argv[2])).run()
