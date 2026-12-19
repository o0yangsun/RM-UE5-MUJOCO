"""Export the visual-only geoms of an MJCF model to a single GLB.

MuJoCo keeps two parallel representations: collision geoms (what physics uses)
and visual-only geoms (contype=0, conaffinity=0, group=2).  Unreal only needs
the latter, so we drop 56k collision geoms and ship the 251 that are visible.

Coordinate contract
-------------------
MuJoCo is Z-up right-handed, metres.  glTF is Y-up right-handed, metres.
``--axis gltf`` (default) applies the standard conversion ``(x, y, z) -> (x, z, -y)``
so the file is a spec-compliant glTF.  ``--axis zup`` writes MuJoCo coordinates
verbatim, for importers where the scene conversion can be turned off.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from trimesh.visual.material import PBRMaterial


def visual_geoms(model: mujoco.MjModel) -> list[int]:
    return [
        i
        for i in range(model.ngeom)
        if int(model.geom_contype[i]) == 0 and int(model.geom_conaffinity[i]) == 0
    ]


def mesh_of(model: mujoco.MjModel, geom_id: int) -> tuple[np.ndarray, np.ndarray] | None:
    """Return (vertices, faces) of a mesh geom in the geom's local frame."""
    if model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_MESH:
        return None
    mid = int(model.geom_dataid[geom_id])
    if mid < 0:
        return None
    va, vn = int(model.mesh_vertadr[mid]), int(model.mesh_vertnum[mid])
    fa, fn = int(model.mesh_faceadr[mid]), int(model.mesh_facenum[mid])
    verts = np.asarray(model.mesh_vert[va : va + vn], dtype=np.float64).reshape(-1, 3)
    faces = np.asarray(model.mesh_face[fa : fa + fn], dtype=np.int64).reshape(-1, 3)
    # NOTE: for mesh geoms MuJoCo stores the mesh half-extents in geom_size, not a
    # scale factor, so it must NOT be applied here. Per-mesh scaling is already
    # baked into mesh_vert at compile time.
    return verts, faces


def convert(pts: np.ndarray, axis: str) -> np.ndarray:
    if axis == "zup":
        return pts
    out = np.empty_like(pts)
    out[:, 0] = pts[:, 0]
    out[:, 1] = pts[:, 2]
    out[:, 2] = -pts[:, 1]
    return out


def force_double_sided(path) -> int:
    """Set doubleSided on every material in an existing GLB.

    trimesh 5.x accepts ``double_sided=`` on PBRMaterial but its glTF writer drops
    it, and the arena is a shell made of many single-sided CAD patches: any patch
    with a flipped winding disappears. Cheaper to patch the JSON chunk than to fix
    winding on 3.5M triangles.
    """
    import struct
    from pathlib import Path

    path = Path(path)
    data = path.read_bytes()
    if data[:4] != b"glTF":
        return 0

    magic, version, _total = struct.unpack_from("<III", data, 0)
    chunks = []
    off = 12
    while off < len(data):
        length, ctype = struct.unpack_from("<II", data, off)
        chunks.append((ctype, data[off + 8 : off + 8 + length]))
        off += 8 + length

    js = json.loads(chunks[0][1].decode("utf-8"))
    count = 0
    for mat in js.get("materials", []):
        if not mat.get("doubleSided", False):
            mat["doubleSided"] = True
            count += 1

    new_json = json.dumps(js, separators=(",", ":")).encode("utf-8")
    new_json += b" " * ((4 - len(new_json) % 4) % 4)  # glTF requires 4-byte alignment

    out = bytearray(b"glTF")
    body = [(0x4E4F534A, new_json)] + chunks[1:]
    total = 12 + sum(8 + len(c[1]) for c in body)
    out += struct.pack("<II", version, total)
    for ctype, payload in body:
        out += struct.pack("<II", len(payload), ctype)
        out += payload
    path.write_bytes(bytes(out))
    return count


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mjcf", type=Path)
    ap.add_argument("-o", "--output", type=Path, default=Path("export/rmuc2027_visual.glb"))
    ap.add_argument("--axis", choices=("gltf", "zup"), default="gltf")
    ap.add_argument("--manifest", type=Path, default=None, help="default: <output>.manifest.json")
    args = ap.parse_args()

    model = mujoco.MjModel.from_xml_path(str(args.mjcf))
    gids = visual_geoms(model)
    print(f"compiled geoms={model.ngeom}  visual-only={len(gids)}")

    materials: dict[tuple[int, int, int, int], PBRMaterial] = {}
    scene = trimesh.Scene()
    skipped = []
    total_tris = 0

    for gid in gids:
        pair = mesh_of(model, gid)
        if pair is None:
            skipped.append((gid, int(model.geom_type[gid])))
            continue
        verts, faces = pair

        # geom pose is already world space in the fused arena (single body)
        rot = np.asarray(model.geom_quat[gid], dtype=np.float64)  # w, x, y, z
        pos = np.asarray(model.geom_pos[gid], dtype=np.float64)
        w, x, y, z = rot
        mat = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
        world = verts @ mat.T + pos
        world = convert(world, args.axis)

        rgba = np.clip(np.asarray(model.geom_rgba[gid], dtype=np.float64), 0, 1)
        key = tuple(int(round(c * 255)) for c in rgba[:3]) + (int(round(rgba[3] * 255)),)
        if key not in materials:
            materials[key] = PBRMaterial(
                baseColorFactor=[key[0], key[1], key[2], key[3]],
                metallicFactor=0.0,
                roughnessFactor=0.85,
                alphaMode="BLEND" if key[3] < 255 else "OPAQUE",
            )

        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or f"geom{gid}"
        tm = trimesh.Trimesh(vertices=world, faces=faces, process=False)
        # Force normal computation into the cache. Without scipy installed trimesh
        # silently falls back and writes a GLB with POSITION only; UE imports that
        # with zero normals and every surface renders black.
        _ = tm.vertex_normals
        tm.visual = trimesh.visual.TextureVisuals(material=materials[key])
        scene.add_geometry(tm, node_name=f"vis_{gid:04d}_{name}", geom_name=f"vis_{gid:04d}")
        total_tris += len(faces)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    scene.export(args.output)
    patched = force_double_sided(args.output)
    size_mb = args.output.stat().st_size / 1e6
    print(f"wrote {args.output}  {size_mb:.1f} MB  nodes={len(scene.geometry)}  tris={total_tris}")
    print(f"  doubleSided materials: {patched}")
    if skipped:
        print(f"skipped {len(skipped)} non-mesh visual geoms: {skipped[:6]}")

    lo = np.vstack([g.bounds[0] for g in scene.geometry.values()]).min(axis=0)
    hi = np.vstack([g.bounds[1] for g in scene.geometry.values()]).max(axis=0)

    manifest = {
        "source_mjcf": str(args.mjcf),
        "axis": args.axis,
        "compiled_geoms": int(model.ngeom),
        "exported_nodes": len(scene.geometry),
        "triangles": int(total_tris),
        "skipped_non_mesh": skipped,
        "bounds_min": [round(float(v), 4) for v in lo],
        "bounds_max": [round(float(v), 4) for v in hi],
        "size": [round(float(v), 4) for v in (hi - lo)],
        "materials": [
            {"rgba255": list(k), "baseColorFactor": [c / 255 for c in k]} for k in materials
        ],
        "timestep_s": float(model.opt.timestep),
        "note": "visual-only geoms (contype=0, conaffinity=0); collision geoms excluded",
    }
    mpath = args.manifest or args.output.with_suffix(args.output.suffix + ".manifest.json")
    mpath.write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"wrote {mpath}")
    print("bounds", manifest["bounds_min"], "->", manifest["bounds_max"], "size", manifest["size"])


if __name__ == "__main__":
    main()
