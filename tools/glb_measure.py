"""测量 GLB 的真实尺寸（支持 KHR_mesh_quantization 反量化）。

UE 导入前先知道模型多大，比导进去再发现缩放错了强。

用法:
    python tools/glb_measure.py a.glb [b.glb ...]
"""
from __future__ import annotations

import json
import struct
import sys
from pathlib import Path

import numpy as np

IDENTITY = np.eye(4)


def read_gltf(path: Path) -> tuple[dict, bytes]:
    d = path.read_bytes()
    assert d[:4] == b"glTF", f"{path} is not a GLB"
    off = 12
    js: dict | None = None
    bin_: bytes = b""
    while off < len(d):
        ln, ty = struct.unpack_from("<II", d, off)
        chunk = d[off + 8 : off + 8 + ln]
        if ty == 0x4E4F534A:
            js = json.loads(chunk.decode("utf-8"))
        elif ty == 0x004E4942:
            bin_ = chunk
        off += 8 + ln
    assert js is not None
    return js, bin_


def trs(node: dict) -> np.ndarray:
    m = IDENTITY.copy()
    if "matrix" in node:
        return np.array(node["matrix"], dtype=np.float64).reshape(4, 4).T
    t = np.array(node.get("translation", [0, 0, 0]), dtype=np.float64)
    r = np.array(node.get("rotation", [0, 0, 0, 1]), dtype=np.float64)  # x,y,z,w
    s = np.array(node.get("scale", [1, 1, 1]), dtype=np.float64)
    x, y, z, w = r
    rot = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    m[:3, :3] = rot * s
    m[:3, 3] = t
    return m


def acc_scale(js: dict, acc_idx: int) -> float:
    """normalized 整数 accessor 的取值要除以类型上限，得到 -1..1。"""
    acc = js["accessors"][acc_idx]
    if not acc.get("normalized"):
        return 1.0
    return 1.0 / {
        5120: 127.0,
        5121: 255.0,
        5122: 32767.0,
        5123: 65535.0,
    }[acc["componentType"]]


def measure(path: Path) -> dict:
    js, _ = read_gltf(path)
    quant = "KHR_mesh_quantization" in (js.get("extensionsRequired") or [])

    lo = np.full(3, np.inf)
    hi = np.full(3, -np.inf)

    def walk(idx: int, parent: np.ndarray) -> None:
        node = js["nodes"][idx]
        world = parent @ trs(node)
        if "mesh" in node:
            for prim in js["meshes"][node["mesh"]]["primitives"]:
                acc = js["accessors"][prim["attributes"]["POSITION"]]
                if "min" not in acc:
                    continue
                s = acc_scale(js, prim["attributes"]["POSITION"])
                corners = np.array(
                    [[x, y, z, 1.0] for x in (acc["min"][0], acc["max"][0])
                     for y in (acc["min"][1], acc["max"][1])
                     for z in (acc["min"][2], acc["max"][2])]
                ) * s
                w = (world @ corners.T).T[:, :3]
                nonlocal lo, hi
                lo = np.minimum(lo, w.min(axis=0))
                hi = np.maximum(hi, w.max(axis=0))
        for c in node.get("children", []):
            walk(c, world)

    for r in js["scenes"][js.get("scene", 0)]["nodes"]:
        walk(r, IDENTITY)

    tris = 0
    for m in js.get("meshes", []):
        for prim in m["primitives"]:
            if "indices" in prim:
                tris += js["accessors"][prim["indices"]]["count"] // 3
    return {
        "file": path.name,
        "quantized": quant,
        "size_m": np.round(hi - lo, 3).tolist(),
        "min": np.round(lo, 3).tolist(),
        "max": np.round(hi, 3).tolist(),
        "tris": tris,
        "materials": len(js.get("materials", [])),
    }


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    for a in sys.argv[1:]:
        r = measure(Path(a))
        print(
            f"{r['file']:<30} size={r['size_m']}  min={r['min']}  "
            f"tris={r['tris']:<6} quant={r['quantized']} mats={r['materials']}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
