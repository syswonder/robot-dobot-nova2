"""Atlas RPC binding used by the trial. Contract IDs are fixed; instance IDs are configured."""
from __future__ import annotations

import asyncio
from datetime import timedelta
import json
from pathlib import Path

from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client
from robonix_api import ATLAS
import yaml


PREFIX = {
    "arm": "robonix/primitive/arm",
    "gripper": "robonix/primitive/gripper",
    "camera": "robonix/primitive/camera",
    "detector": "robonix/service/perception/object_detect",
    "planner": "robonix/service/grasp_planning",
    "motion": "robonix/service/manipulation",
}


def dumps(data):
    return json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(",", ":"))


def load_yaml(path):
    with Path(path).open() as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"Expected a mapping in {path}")
    return data


class AtlasClient:
    def __init__(self, provider, bindings):
        self.provider = provider
        self.bindings = bindings

    async def _call(self, group, method, arguments):
        target = self.bindings[group]
        contract = f"{PREFIX[group]}/{method}"
        cap = ATLAS.find_unique_capability(contract_id=contract, provider_id=target, transport="mcp")
        # This call owns the edge lifetime. Avoid retaining closed edges in the provider.
        edge = ATLAS.connect_capability(consumer_id=self.provider.id, provider_id=cap.provider_id,
                                        contract_id=contract, transport="mcp")
        try:
            timeout = timedelta(seconds=75)
            async with streamablehttp_client(edge.endpoint, timeout=timeout, sse_read_timeout=timeout) as (read, write, _):
                async with ClientSession(read, write, read_timeout_seconds=timeout) as session:
                    await session.initialize()
                    reply = await session.call_tool(method, arguments)
            if reply.isError:
                raise RuntimeError(f"{contract}: MCP transport or handler error")
            response = reply.structuredContent
            if response is None:
                response = json.loads("".join(item.text for item in reply.content if hasattr(item, "text")))
            if not response["ok"]:
                raise RuntimeError(f"{contract}: {response['message']}")
            return json.loads(response["result_json"])
        finally:
            edge.close()

    def call(self, group, method, **arguments):
        return asyncio.run(self._call(group, method, arguments))

    def exchange(self, group, method, payload):
        return self.call(group, method, request_json=dumps(payload))


async def respond(response_type, fn, *args):
    try:
        result = await asyncio.to_thread(fn, *args)
        return response_type(ok=True, message="", result_json=dumps(result))
    except Exception as exc:
        return response_type(ok=False, message=str(exc), result_json="{}")
