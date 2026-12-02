"""Publish the model supplied by the Nova2 deployment."""

import asyncio
import json
from pathlib import Path
from robonix_api import Err, Ok, Primitive
from pick_pilot_mcp import Empty_Request, Empty_Response
from .model import RobotDescription

provider = Primitive(
    id="robot_description",
    namespace="robonix/primitive/robot_description",
    pkg_root=Path(__file__).resolve().parents[1],
)
component = None


@provider.on_init
def initialize(config):
    global component
    try:
        component = RobotDescription(config, None)
        return Ok()
    except Exception as error:
        return Err(str(error))


@provider.on_activate
def activate():
    return Ok() if component is not None else Err("Provider must be initialized")


@provider.on_deactivate
@provider.on_shutdown
def shutdown():
    return Ok()


@provider.mcp("robonix/primitive/robot_description/model")
async def model(request: Empty_Request) -> Empty_Response:
    try:
        if component is None:
            raise RuntimeError("Provider must be initialized")
        result = await asyncio.to_thread(component.model)
        return Empty_Response(
            ok=True, message="", result_json=json.dumps(result, allow_nan=False)
        )
    except Exception as error:
        return Empty_Response(ok=False, message=str(error), result_json="{}")


if __name__ == "__main__":
    provider.run()
