import os
from pathlib import Path


def path(name):
    value = Path(name)
    if value.is_absolute():
        return value
    explicit = os.environ.get("ROBONIX_PICK_CONFIG_ROOT")
    if explicit:
        return Path(explicit) / value
    # Soma starts on-demand skills from the package directory. Its deployment
    # log directory still identifies the owning manifest; never use package CWD
    # as an implicit source of another robot's calibration.
    for variable in ("SCRIBE_LOG_DIR", "RBNX_INVOCATION_CWD"):
        location = os.environ.get(variable)
        if location:
            location = Path(location).resolve()
            for candidate in (location, *location.parents):
                if (candidate / "robonix_manifest.yaml").is_file():
                    return candidate / value
    raise ValueError(
        "INVALID_CONFIG: set ROBONIX_PICK_CONFIG_ROOT to the deployment directory"
    )
