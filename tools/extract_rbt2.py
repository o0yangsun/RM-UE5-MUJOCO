"""从 robot-teardown 的 HTML 里解出内嵌网格（RBT2 格式），写成 STL。

格式（逆向自 HTML 内的 decode() 函数）：

    uint32  magic 'RBT2'
    uint16  ?            (跳过，恒为 1)
    uint16  count
    每个网格:
        uint8   nameLen, name[nameLen]  (UTF-8)
        uint8   hasNormal (1/0)
        uint8   indexWidth (2 或 4)
        uint32  nv, uint32 nt
        float32 min[3], float32 size[3]
        int16   pos[nv*3]      # 量化：p = min + (raw/32767 + 1) * 0.5 * size
        int8    nrm[nv*3]      # 仅 hasNormal，值域 /127
        index   nt*3 个（uint16 或 uint32）

用法:
    python tools/extract_rbt2.py <html> <输出目录>
"""
from __future__ import annotations

import base64
import json
import re
import struct
import sys
from pathlib import Path

import numpy as np


def parse_rbt2(buf: bytes):
    if buf[:4] != b"RBT2":
        raise ValueError("magic 不是 RBT2")
    count = struct.unpack_from("<H", buf, 6)[0]
    off = 8
    out = []
    for _ in range(count):
        nl = buf[off]
        off += 1
        name = buf[off:off + nl].decode("utf-8")
        off += nl
        has_n = buf[off] == 1
        off += 1
        iw = buf[off]
        off += 1
        nv, nt = struct.unpack_from("<II", buf, off)
        off += 8
        mn = np.array(struct.unpack_from("<fff", buf, off), dtype=np.float64)
        off += 12
        sz = np.array(struct.unpack_from("<fff", buf, off), dtype=np.float64)
        off += 12

        raw = np.frombuffer(buf, dtype="<i2", count=nv * 3, offset=off).astype(np.float64)
        off += nv * 6
        raw = raw.reshape(-1, 3)
        pos = mn + (raw / 32767.0 + 1.0) * 0.5 * sz

        nrm = None
        if has_n:
            nraw = np.frombuffer(buf, dtype="<i1", count=nv * 3, offset=off).astype(np.float64)
            off += nv * 3
            nrm = (nraw / 127.0).reshape(-1, 3)

        dtype = "<u2" if iw == 2 else "<u4"
        faces = np.frombuffer(buf, dtype=dtype, count=nt * 3, offset=off).astype(np.int64)
        off += nt * 3 * iw
        faces = faces.reshape(-1, 3)

        out.append({"name": name, "pos": pos, "normals": nrm, "faces": faces})
    return out, off


def write_binary_stl(path: Path, pos: np.ndarray, faces: np.ndarray) -> None:
    tri = pos[faces]                                   # (F,3,3)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, np.where(ln == 0, 1, ln))
    data = np.zeros((len(faces), 12), dtype=np.float32)
    data[:, 0:3] = n
    data[:, 3:12] = tri.reshape(-1, 9)
    header = b"RBT2 extracted".ljust(80, b"\0")
    with open(path, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(faces)))
        rec = np.zeros(len(faces), dtype=[("n", "<f4", 3), ("v", "<f4", 9), ("a", "<u2")])
        rec["n"] = n.astype(np.float32)
        rec["v"] = tri.reshape(-1, 9).astype(np.float32)
        f.write(rec.tobytes())


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    html = Path(sys.argv[1])
    out_dir = Path(sys.argv[2])
    out_dir.mkdir(parents=True, exist_ok=True)

    text = html.read_text(encoding="utf-8", errors="replace")
    m = re.search(r'window\.__ROBOT_BIN__\s*=\s*"([^"]+)"', text)
    if not m:
        print("找不到 window.__ROBOT_BIN__")
        return 1
    blob = base64.b64decode(m.group(1))
    print(f"base64 解出 {len(blob)} 字节")

    meshes, used = parse_rbt2(blob)
    print(f"解析出 {len(meshes)} 个网格，消费 {used}/{len(blob)} 字节")

    report = []
    for g in meshes:
        path = out_dir / f"{g['name']}.STL"
        write_binary_stl(path, g["pos"], g["faces"])
        lo = g["pos"].min(axis=0)
        hi = g["pos"].max(axis=0)
        size = hi - lo
        has_n = g["normals"] is not None
        report.append({
            "name": g["name"],
            "tris": int(len(g["faces"])),
            "verts": int(len(g["pos"])),
            "normals": bool(has_n),
            "size_m": [round(float(x), 4) for x in size],
            "file_kb": round(path.stat().st_size / 1024, 1),
        })
        print(f"{g['name']:<26} tris={len(g['faces']):<7} verts={len(g['pos']):<7} "
              f"normals={has_n!s:<5} size={size[0]:.3f}x{size[1]:.3f}x{size[2]:.3f}m "
              f"-> {path.name} ({report[-1]['file_kb']}KB)")

    (out_dir / "_rbt2_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
