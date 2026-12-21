"""JSON protocol and sensor contract shared by ROS and inference Python versions."""

from catbot_description import ACTION_NAMES as _DESCRIPTION_ACTION_NAMES
from catbot_description import finite_values, profile_hash

VERSION = 1
MAX_LINE_BYTES = 131072
HARDWARE_CONTRACT_VERSION = 6
LEGACY_CONTRACT_VERSION = 2
SHA256_HEX_LENGTH = 64

# Deliberately checked against the exported contract; changes require a new version.
OBSERVATION_FIELDS = (
    ("base_height_quaternion", 5),
    ("heading_linear_velocity", 3),
    ("base_angular_velocity", 3),
    ("joint_positions", 12),
    ("joint_velocities", 12),
    ("command", 3),
    ("previous_action", 12),
    ("previous_action_delta", 12),
    ("normalized_air_time", 4),
    ("previous_contact", 4),
    ("has_stance", 4),
    ("gait_sin", 1),
    ("gait_cos", 1),
    ("gait_blend", 1),
    ("motion_travel", 12),
    ("motion_progress", 1),
)
HARDWARE_DIMENSION = 34


def observation_fields(contract: dict[str, object]) -> tuple[tuple[str, int], ...]:
    """Only the two explicitly supported training layouts are deployable."""
    version = contract["version"]
    if type(version) is not int or version not in (3, 6):
        raise ValueError(
            "Incompatible policy observation/action contract: expected version 3 or 6"
        )
    return OBSERVATION_FIELDS + (
        (("hardware", HARDWARE_DIMENSION),)
        if version == HARDWARE_CONTRACT_VERSION
        else ()
    )


def hardware_values(values: object) -> list[float]:
    checked = finite_values(values, HARDWARE_DIMENSION, "hardware")
    if any(not 0 <= value <= 1 for value in checked):
        raise ValueError("Hardware observations must be normalized to [0, 1]")
    return checked


# Single definition lives in catbot_description; list form is the
# contract/metadata representation consumers already expect.
ACTION_NAMES = list(_DESCRIPTION_ACTION_NAMES)
LOCAL_FIELDS = {
    "command",
    "previous_action",
    "previous_action_delta",
    "gait_sin",
    "gait_cos",
    "gait_blend",
}
FEEDBACK_FIELDS = tuple(
    (name, size) for name, size in OBSERVATION_FIELDS if name not in LOCAL_FIELDS
)


def validate_feedback(values: object) -> dict[str, object]:
    if not isinstance(values, dict):
        raise TypeError("Feedback must be a named snapshot")
    result = {}
    for name, size in FEEDBACK_FIELDS:
        value = values[name]
        checked = finite_values(
            [value] if name == "motion_progress" else value,
            size,
            name,
            allow_bool=name in ("previous_contact", "has_stance"),
        )
        result[name] = checked[0] if name == "motion_progress" else checked
    if "hardware" in values:
        result["hardware"] = hardware_values(values["hardware"])
    return result


OBSERVATION_DIMENSION = sum(size for _, size in OBSERVATION_FIELDS)


def validate_provider_contract(
    value: object,
    metadata: dict[str, object],
    mapping: object,
    description: dict[str, object] | None = None,
) -> None:
    """Check checkpoint provenance and the effective robot configuration."""
    error = "Provider model, policy contract, settings or mapping mismatch"
    if not isinstance(value, dict):
        raise TypeError(error)
    version = value.get("version")
    if type(version) is not int or version not in (1, 2):
        raise ValueError(error)
    contract = metadata["policy_contract"]
    if (
        isinstance(contract, dict)
        and contract.get("version") == HARDWARE_CONTRACT_VERSION
    ):
        hardware_values(value.get("hardware"))
    configured = bool(
        description and (description.get("geometry") or description.get("model"))
    )
    if version == LEGACY_CONTRACT_VERSION:
        effective_hash = value.get("model_sha256")
        if (
            not configured
            or not isinstance(effective_hash, str)
            or len(effective_hash) != SHA256_HEX_LENGTH
            or any(c not in "0123456789abcdef" for c in effective_hash)
        ):
            raise ValueError(error)
    if (
        (version == 1 and configured)
        or value.get("model_sha256" if version == 1 else "source_model_sha256")
        != metadata["model_sha256"]
        or value.get("policy_contract") != metadata["policy_contract"]
        or value.get("settings") != metadata["settings"]
        or value.get("mapping") != mapping
    ):
        raise ValueError(error)
    if description and (
        value.get("robot_profile_sha256") != profile_hash(description)
        or any(
            value.get(key) != description.get(key)
            for key in ("geometry", "model", "world")
        )
    ):
        raise ValueError(error)
