"""Validate recorded UAMC schemas before native replay or deserialization."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

# Topics whose wire type changed; all other UAMC topics are validated by full hash.
PAIRS = {
    "/authority/status": "AuthorityStatus", "/mission/status": "MissionStatus",
    "/mission/result": "MissionStatus", "/drive/request": "DriveRequest",
    "/drive/authorized": "AuthorizedDrive", "/mission/intent": "DriveIntent",
    "/perception/stopping": "StoppingAssessment", "/mission/basic_state": "BasicState",
}


def validate_topics(topics):
    share = Path(get_package_share_directory("uamc_interfaces"))
    seen = {}
    for topic in topics:
        name, kind = topic.name, topic.type
        if name in seen and seen[name] != kind:
            raise ValueError(f"Conflicting recorded types for {name}: {seen[name]} and {kind}")
        seen[name] = kind
        if name in PAIRS:
            allowed = {f"uamc_interfaces/msg/{PAIRS[name]}{suffix}" for suffix in ("", "V2")}
            if kind not in allowed:
                raise ValueError(f"Unexpected type for {name}: {kind}")
        if not kind.startswith("uamc_interfaces/"):
            continue
        parts = kind.split("/")
        try:
            category, typename = parts[1:]
            base = typename.split("_")[0] if category in ("srv", "action") else typename
            data = json.loads((share / category / f"{base}.json").read_text())
            hashes = {entry["type_name"]: entry["hash_string"] for entry in data["type_hashes"]}
            expected = hashes[kind]
        except (OSError, ValueError, KeyError, IndexError) as exc:
            raise ValueError(f"Unknown schema for {name}: {kind}") from exc
        observed = topic.type_description_hash
        if topic.serialization_format != "cdr" or not observed or observed != expected:
            raise ValueError(f"Invalid serialization or hash for {name}: {kind}, {topic.serialization_format}, hash {observed!r}; expected {expected}")
    return seen


class DecodedFields:
    """Expose unchanged scorer field names for the versioned composite fields."""
    def __init__(self, message):
        self.message = message

    def __getattr__(self, name):
        if name in ("session_id", "arm_id", "run_id"):
            return getattr(self.message.identity, name)
        sources = {"lane_stamp": "lane_source", "request_stamp": "request_source",
                   "camera_stamp": "camera_source", "scan_stamp": "scan_source"}
        if name in sources:
            return getattr(self.message, sources[name]).stamp
        return getattr(self.message, name)


def decoded_fields(message):
    return DecodedFields(message) if hasattr(message, "identity") else message
