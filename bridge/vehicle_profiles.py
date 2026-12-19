"""Vehicle registry shared by the launcher and physics builder."""
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
REGISTRY=ROOT/"config/vehicles.json"


def load_profiles():
    data=json.loads(REGISTRY.read_text(encoding="utf-8"))
    profiles={p["id"]:p for p in data["vehicles"]}
    if data["default"] not in profiles:
        raise ValueError("Invalid default vehicle")
    return data["default"],profiles


def resolve_vehicle(identifier=None,role="player"):
    default,profiles=load_profiles()
    profile=profiles[identifier or default]
    if role not in profile["roles"] or profile["layout"] not in ("arm_v8","heavy_42mm"):
        raise ValueError(f"Vehicle {profile['id']} does not have a supported {role} physics adapter")
    path=(ROOT/profile["mjcf"]).resolve()
    if not path.is_relative_to(ROOT) or not path.is_file():
        raise FileNotFoundError(path)
    return profile,path
