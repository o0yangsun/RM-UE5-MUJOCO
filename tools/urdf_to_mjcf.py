"""Convert a URDF into a MuJoCo-ready MJCF, adding what URDF lacks.

Why this exists
---------------
MuJoCo can *load* URDF directly (``mujoco.MjSpec.from_file("robot.urdf")``), but a
URDF describes structure only. It has no actuators, no damping, no contact or
solver tuning -- those live in ``<transmission>`` for Gazebo/ROS, which MuJoCo's
URDF parser ignores. Load a URDF as-is and ``nu == 0``: the robot collapses under
gravity within two seconds (measured: 4.14 rad of joint drift on SO-101).

This tool turns that structure into a usable MJCF:

  * one ``<position>`` actuator per hinge/slide joint, gain from ``--kp``/``--kv``
    (URDF has no gain data, so a default is imposed -- override per joint later)
  * ``ctrlrange`` inherited from the joint limit, so the controller cannot ask for
    a pose outside the mechanical range
  * ``damping`` and ``armature`` on each joint, since URDF ``<dynamics>`` is almost
    always absent and MuJoCo without damping oscillates forever
  * absolute ``meshdir`` so the output XML works from anywhere

What it cannot recover from URDF: gear ratios, mimic couplings, joint friction
from ``<dynamics>``, and per-joint gains. Inspect the printed warnings.

    python tools/urdf_to_mjcf.py robot.urdf -o robot_mjcf.xml
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

import mujoco
import numpy as np


def scan_urdf(raw: str) -> dict[str, int]:
    """Count elements that MuJoCo's URDF parser silently drops."""
    return {
        "transmission": len(re.findall(r"<transmission\b", raw)),
        "mimic": len(re.findall(r"<mimic\b", raw)),
        "dynamics": len(re.findall(r"<dynamics\b", raw)),
        "gazebo": len(re.findall(r"<gazebo\b", raw)),
    }


def set_first_dof(obj, attr: str, value: float) -> None:
    """MjsJoint.damping/armature are per-DOF [3,1] arrays; a hinge only uses DOF 0."""
    try:
        setattr(obj, attr, value)
    except TypeError:
        setattr(obj, attr, np.array([[value], [0.0], [0.0]]))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("urdf", type=Path)
    ap.add_argument("-o", "--output", type=Path, required=True)
    ap.add_argument("--kp", type=float, default=50.0, help="position actuator gain (default 50)")
    ap.add_argument("--kv", type=float, default=-1.0, help="damping gain; -1 lets MuJoCo derive critical damping")
    ap.add_argument("--damping", type=float, default=1.0, help="joint damping to add where URDF has none")
    ap.add_argument("--armature", type=float, default=0.005, help="joint armature (rotor inertia proxy)")
    ap.add_argument("--force-limit", type=float, default=3.0,
                    help="symmetric torque limit per actuator in N.m (default 3.0, roughly an STS3215)")
    ap.add_argument("--collision", choices=("world-only", "self", "none"), default="world-only",
                    help="world-only: collide with the environment but not with itself (default). "
                         "URDF meshes interpenetrate at every joint, so 'self' makes the servo fight contacts")
    args = ap.parse_args()

    raw = args.urdf.read_text(encoding="utf-8", errors="ignore")
    dropped = scan_urdf(raw)

    spec = mujoco.MjSpec.from_file(str(args.urdf))
    # Mesh paths in the output must not depend on the CWD. URDF mesh filenames often
    # already carry an "assets/" prefix, in which case meshdir must be the URDF folder
    # itself or the path ends up as assets/assets/....
    assets = args.urdf.parent / "assets"
    files = [m.file for m in spec.meshes]
    prefixed = any(f.replace("\\", "/").startswith("assets/") for f in files)
    if prefixed or not assets.exists():
        spec.meshdir = str(args.urdf.parent)
    else:
        spec.meshdir = str(assets)

    # Collision masks. A URDF gives one mesh per link used as BOTH visual and collider,
    # and neighbouring CAD meshes interpenetrate at every joint (measured: 12 contacts at
    # t=0 on a flat floor, which makes the servo fight them and the arm drift). MuJoCo's
    # MJCF splits visual/collision classes for exactly this reason.
    # contype=2 / conaffinity=1 collides with the arena (contype=1, conaffinity=1) but
    # not with other robot geoms.
    mask = {"world-only": (2, 1), "self": (1, 1), "none": (0, 0)}[args.collision]
    for geom in spec.geoms:
        geom.contype = mask[0]
        geom.conaffinity = mask[1]

    added = []
    for joint in spec.joints:
        if joint.type not in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE):
            continue
        # MjsJoint.damping/armature come back as 1-element arrays on some versions.
        if float(np.ravel(joint.damping)[0]) == 0.0:
            set_first_dof(joint, "damping", args.damping)
        if float(np.ravel(joint.armature)[0]) == 0.0:
            set_first_dof(joint, "armature", args.armature)

        act = spec.add_actuator(name=f"a_{joint.name}")
        act.target = joint.name
        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
        act.set_to_position(kp=args.kp, kv=args.kv, inheritrange=True)
        # Torque ceiling: a position servo without a force limit can launch the arm.
        act.forcelimited = True
        act.forcerange = [-args.force_limit, args.force_limit]
        added.append(joint.name)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(spec.to_xml(), encoding="utf-8")

    model = spec.compile()
    print(f"wrote {args.output}")
    print(f"  nbody={model.nbody} njnt={model.njnt} nu={model.nu} nq={model.nq} ngeom={model.ngeom} neq={model.neq}")
    print(f"  actuators ({len(added)}): {', '.join(added)}")

    noisy = {k: v for k, v in dropped.items() if v}
    if noisy:
        print("\n  URDF 里有、但 MuJoCo 解析器不处理的元素：")
        for k, v in noisy.items():
            note = {
                "transmission": "减速比/传动方式 → 本工具用统一的 --kp 代替，实际增益需按舵机重新标定",
                "mimic": "联动关节 → MuJoCo 不支持，需手动改写成 <equality><joint> 约束",
                "dynamics": "关节阻尼/摩擦 → 已用 --damping 统一补，原值丢失",
                "gazebo": "Gazebo 专用标签 → 与 MuJoCo 无关，直接丢弃",
            }[k]
            print(f"    {k}: {v} 个 — {note}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
