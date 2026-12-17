"""Read the same R1 Pro URDF for the viewer and the on-robot motion checks."""
import json as _sdk_json
from pathlib import Path as _SDKPath


_SDK_HARDWARE = _SDKPath("/opt/galaxea/body/hardware.json")
# Match SDK 2.4.0's moca_adapter launch selection for verified ECU variants.
# An unknown ECU must not silently select another model.
_SDK_MODELS = {"E3": "r1pro_2026.urdf", "E4": "r1pro.urdf"}


class SDKModelError(ValueError):
    """No unambiguous model can be loaded from this installation."""


def _sdk_unique_fields(fields):
    result = dict(fields)
    if len(result) != len(fields):
        raise ValueError("Duplicate hardware field")
    return result


def read_sdk_model():
    try:
        with _SDK_HARDWARE.open("rb") as stream:
            data = stream.read(65537)
        if len(data) > 65536:
            raise ValueError
        hardware = _sdk_json.loads(data.decode("utf-8"), object_pairs_hook=_sdk_unique_fields)
        ecu = hardware["R1-PRO"]["ECU"]
    except (OSError, KeyError, TypeError, ValueError, RecursionError) as exc:
        raise SDKModelError("无法从 hardware.json 确认 R1 Pro 硬件版本") from exc
    if not isinstance(ecu, str) or ecu not in _SDK_MODELS:
        raise SDKModelError("R1 Pro 的 ECU 版本未适配，无法确认模型")
    try:
        root = _SDKPath.home() / "galaxea/sdk/r1pro_urdf/share/r1pro_urdf"
        source = root / "urdf" / _SDK_MODELS[ecu]
        with source.open("rb") as stream:
            raw = stream.read(262145)
        if not raw or len(raw) > 262144 or b"\0" in raw or b"<!DOCTYPE" in raw or b"<!ENTITY" in raw:
            raise ValueError
        return source, raw.decode("utf-8")
    except (OSError, ValueError, RuntimeError) as exc:
        raise SDKModelError("无法读取与 ECU 匹配的 SDK 关节模型") from exc
