"""Validate the educational simulator transport contract."""
import json
import math

MAX_CONFIG_BYTES = 4096
BOUNDS = {
    "launch_lat": (-90, 90), "launch_lon": (-180, 180),
    "payload_lat": (-90, 90), "payload_lon": (-180, 180),
    "payload_alt": (0, 1_000_000),
    "land_lat": (-90, 90), "land_lon": (-180, 180),
}


class MissionInputError(ValueError):
    """An invalid client message."""


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise MissionInputError("Duplicate JSON field.")
        result[key] = value
    return result


def _reject_nonfinite_constant(token):
    raise MissionInputError(f"Non-finite JSON constant: {token}.")


def parse_config(raw):
    if not isinstance(raw, str):
        raise MissionInputError("Mission message is too large.")
    try:
        encoded = raw.encode("utf-8")
    except UnicodeEncodeError as exc:
        raise MissionInputError("Invalid mission JSON encoding.") from exc
    if len(encoded) > MAX_CONFIG_BYTES:
        raise MissionInputError("Mission message is too large.")
    try:
        data = json.loads(
            raw,
            object_pairs_hook=_unique_object,
            parse_constant=_reject_nonfinite_constant,
        )
    except MissionInputError:
        raise
    except (ValueError, RecursionError) as exc:
        raise MissionInputError("Invalid mission JSON.") from exc
    if not isinstance(data, dict) or set(data) != set(BOUNDS):
        raise MissionInputError("Provide exactly the seven mission fields.")
    result = {}
    for key, (low, high) in BOUNDS.items():
        value = data[key]
        if type(value) not in (int, float) or not low <= value <= high:
            raise MissionInputError(f"{key} must be a number between {low} and {high}.")
        if not math.isfinite(value):
            raise MissionInputError(f"{key} must be finite.")
        result[key] = float(value)
    return result
