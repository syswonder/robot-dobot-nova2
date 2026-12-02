"""Deployment-owned robot description and tool geometry publication."""

from pathlib import Path
import xml.etree.ElementTree as ET

from .paths import path


class RobotDescription:
    def __init__(self, config, client):
        self.client = client
        self.config = config

    def model(self):
        config = self.config
        filename = path(config["urdf_path"]).resolve()
        root = ET.parse(filename).getroot()
        joints = [
            joint.get("name")
            for joint in root.findall("joint")
            if joint.get("type") != "fixed"
        ]
        names = config.get("joint_names", joints)
        if not names or len(set(names)) != len(names) or not set(names) <= set(joints):
            raise ValueError("INVALID_MODEL: invalid configured joint names")
        links = {link.get("name") for link in root.findall("link")}
        if config["tip_link"] not in links:
            raise ValueError("INVALID_MODEL: configured tool link absent from URDF")
        for mesh in root.findall(".//mesh"):
            value = mesh.get("filename")
            if value.startswith("package://"):
                package, relative = value[len("package://") :].split("/", 1)
                value = str(path(config["package_paths"][package]) / relative)
            resolved = (
                Path(value) if Path(value).is_absolute() else filename.parent / value
            )
            if not resolved.is_file():
                raise ValueError(f"INVALID_MODEL: missing mesh {resolved}")
            mesh.set("filename", str(resolved.resolve()))
        return {
            "format": "urdf",
            "collision_model_complete": config.get("collision_model_complete", False),
            "xml": ET.tostring(root, encoding="unicode"),
            "joint_names": names,
            "tip_link": config["tip_link"],
            "tool_offset_m": config.get("tool_offset_m", [0, 0, 0]),
            "tool_from_site_xyzw": config.get("tool_rotation_xyzw", [0, 0, 0, 1]),
            "velocity_limits": config.get("velocity_limits", [1.0] * len(names)),
            "acceleration_limits": config.get(
                "acceleration_limits", [2.0] * len(names)
            ),
        }
