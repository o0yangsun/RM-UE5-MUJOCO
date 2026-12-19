"""把一个 MJCF 里每个 body 的可视网格烘焙成独立 GLB（供 UE 逐 body 驱动）。

思路与 tools/so101_mjcf.py 一致：
  · 收集 body 下所有非 collision 的 mesh geom（arm_v8 用 class="visual"/"collision" 区分）
  · 把 geom 的 pos/quat 烘焙进顶点 => 得到"body 坐标系下的网格"
  · 预旋转 -90° 绕 X，抵消 trimesh 导出 GLB 时的 Y-up 误标（否则 UE 里 Y/Z 对调）
  · 文件名带 body 索引，UE 侧据此打 RMUE:<索引> 标签

用法:
    python tools/mjcf_bodies_glb.py <model.xml> <输出目录>
"""
from __future__ import annotations

import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh


def vec(s, default=(0.0, 0.0, 0.0)):
    if not s:
        return np.array(default, dtype=np.float64)
    return np.array([float(x) for x in s.split()], dtype=np.float64)


def quat_to_mat(q):
    """MuJoCo quat = (w, x, y, z)。"""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    xml_path = Path(sys.argv[1])
    out_dir = Path(sys.argv[2])
    out_dir.mkdir(parents=True, exist_ok=True)

    root = ET.parse(xml_path).getroot()
    compiler = root.find("compiler")
    meshdir = compiler.get("meshdir", "") if compiler is not None else ""
    base = (xml_path.parent / meshdir).resolve()

    meshes = {}
    for m in root.findall("asset/mesh"):
        name = m.get("name") or Path(m.get("file")).stem
        meshes[name] = base / m.get("file")
    missing = [str(p) for p in meshes.values() if not p.exists()]
    if missing:
        print("缺少网格文件:")
        for p in missing[:6]:
            print("   ", p)
        return 1

    report = []
    body_index = 0

    def walk(body):
        nonlocal body_index
        body_index += 1
        idx = body_index
        name = body.get("name", f"body{idx}")
        pieces = []
        for g in body.findall("geom"):
            if g.get("class") == "collision":
                continue
            mname = g.get("mesh")
            if mname is None:
                # primitive 几何（轮子/圆柱/方块等）也要画出来，否则车体会"缺轮子"
                gtype = g.get("type")
                size = vec(g.get("size"), (0.0, 0.0, 0.0))
                if gtype == "cylinder" and size[0] > 0:
                    mesh = trimesh.creation.cylinder(radius=float(size[0]),
                                                     height=float(size[1]) * 2.0, sections=32)
                elif gtype == "sphere" and size[0] > 0:
                    mesh = trimesh.creation.icosphere(radius=float(size[0]))
                elif gtype == "box" and size[0] > 0:
                    mesh = trimesh.creation.box(extents=[float(x) * 2.0 for x in size])
                elif gtype == "capsule" and size[0] > 0:
                    mesh = trimesh.creation.capsule(radius=float(size[0]), height=float(size[1]) * 2.0)
                else:
                    continue
            else:
                if mname not in meshes:
                    continue
                mesh = trimesh.load(meshes[mname], force="mesh")
            T = np.eye(4)
            T[:3, :3] = quat_to_mat(vec(g.get("quat"), (1, 0, 0, 0)))
            T[:3, 3] = vec(g.get("pos"))
            mesh.apply_transform(T)
            pieces.append(mesh)
        if pieces:
            merged = trimesh.util.concatenate(pieces)
            Rz = trimesh.transformations.rotation_matrix(-np.pi / 2.0, [1.0, 0.0, 0.0])
            merged.apply_transform(Rz)
            merged.visual = trimesh.visual.TextureVisuals(
                material=trimesh.visual.material.PBRMaterial(
                    baseColorFactor=[196, 194, 190, 255], metallicFactor=0.0, roughnessFactor=0.5))
            safe = "".join(c if c.isalnum() or c in "._-" else "_" for c in name)
            out = out_dir / f"b{idx:02d}_{safe}.glb"
            merged.export(out)
            size = merged.bounds[1] - merged.bounds[0]
            report.append({"body_index": idx, "body": name, "file": out.name,
                           "tris": int(len(merged.faces)),
                           "size_m": [round(float(x), 4) for x in size]})
        for child in body.findall("body"):
            walk(child)

    for b in root.findall("worldbody/body"):
        walk(b)

    for r in report:
        print(f"body[{r['body_index']:>2}] {r['body']:<24} tris={r['tris']:<7} "
              f"size={r['size_m'][0]:.3f}x{r['size_m'][1]:.3f}x{r['size_m'][2]:.3f}m -> {r['file']}")
    (out_dir / "_bodies.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n共 {len(report)} 个带可视网格的 body（MJCF 里总 body 数 {body_index}）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
