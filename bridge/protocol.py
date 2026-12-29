"""RMUE pose-stream protocol v1, plus the MuJoCo <-> Unreal transform contract.

Packet layout (little endian, all fields packed without padding)::

    header  24 B   <4s B B H B B H I Q
      magic       b"RMUE"
      version     1
      msg_type    1 = poses
      count       bodies carried by this packet
      chunk       chunk index (0-based)
      chunks      total chunks in this frame
      reserved    must be 0
      seq         frame counter, increments once per published frame
      sim_us      simulation time in microseconds

    body    32 B   <H H 3f 4f
      body_id     stable body tag (0 = world, never sent); 100–119 are referee and drive telemetry
      flags       bit0 visible, bits1-15 reserved
      pos_cm      Unreal world position, centimetres
      quat_xyzw   Unreal FQuat components, left-handed

A frame may span several datagrams when body_count exceeds what fits in one
MTU; receivers must reassemble by (seq, chunk) and drop incomplete frames.

Transform contract
------------------
MuJoCo: Z-up, right-handed, metres, quaternion (w, x, y, z).
Unreal: Z-up, left-handed, centimetres, FQuat (x, y, z, w).

    p_ue  = (  x, -y,  z ) * 100
    q_ue  = ( -qx, qy, -qz, qw )

This is the same convention UnrealRoboticsLab documents in ``MjUtils.h``, so a
bridge built on this module can be swapped for URLab without re-authoring assets.
``test_contract`` proves the mapping is an isometry and round-trips exactly.
"""

from __future__ import annotations

import struct

MAGIC = b"RMUE"
VERSION = 1
MSG_POSES = 1

HEADER = struct.Struct("<4sBBHBBHIQ")
BODY = struct.Struct("<HH3f4f")
HEADER_SIZE = HEADER.size  # 24
BODY_SIZE = BODY.size  # 32

FLAG_VISIBLE = 1 << 0

# Conservative payload so a frame never fragments at the IP layer.
MAX_DATAGRAM = 1400
BODIES_PER_CHUNK = (MAX_DATAGRAM - HEADER_SIZE) // BODY_SIZE  # 43


class ProtocolError(ValueError):
    pass


def mj_to_ue_pos(xyz: tuple[float, float, float] | list[float]) -> tuple[float, float, float]:
    x, y, z = xyz
    return (x * 100.0, -y * 100.0, z * 100.0)


def ue_to_mj_pos(xyz: tuple[float, float, float] | list[float]) -> tuple[float, float, float]:
    x, y, z = xyz
    return (x / 100.0, -y / 100.0, z / 100.0)


def mj_to_ue_quat(q: tuple[float, float, float, float] | list[float]) -> tuple[float, float, float, float]:
    """(w, x, y, z) right-handed -> (x, y, z, w) left-handed."""
    w, x, y, z = q
    return (-x, y, -z, w)


def ue_to_mj_quat(q: tuple[float, float, float, float] | list[float]) -> tuple[float, float, float, float]:
    """(x, y, z, w) left-handed -> (w, x, y, z) right-handed."""
    x, y, z, w = q
    return (w, -x, y, -z)


def encode_frame(seq: int, sim_us: int, bodies: list[tuple[int, int, tuple, tuple]]) -> list[bytes]:
    """Bodies are (body_id, flags, mj_pos_m, mj_quat_wxyz); returned already chunked."""
    packets: list[bytes] = []
    chunks = [bodies[i : i + BODIES_PER_CHUNK] for i in range(0, len(bodies), BODIES_PER_CHUNK)] or [[]]
    for idx, chunk in enumerate(chunks):
        head = HEADER.pack(MAGIC, VERSION, MSG_POSES, len(chunk), idx, len(chunks), 0, seq, sim_us)
        out = bytearray(head)
        for body_id, flags, pos, quat in chunk:
            up = mj_to_ue_pos(pos)
            uq = mj_to_ue_quat(quat)
            out += BODY.pack(body_id, flags, up[0], up[1], up[2], uq[0], uq[1], uq[2], uq[3])
        packets.append(bytes(out))
    return packets


def decode_header(data: bytes) -> tuple[int, int, int, int, int, int, int]:
    if len(data) < HEADER_SIZE:
        raise ProtocolError(f"short packet: {len(data)} < {HEADER_SIZE}")
    magic, ver, mtype, count, chunk, chunks, _res, seq, sim_us = HEADER.unpack_from(data, 0)
    if magic != MAGIC:
        raise ProtocolError(f"bad magic {magic!r}")
    if ver != VERSION:
        raise ProtocolError(f"unsupported version {ver}")
    if mtype != MSG_POSES:
        raise ProtocolError(f"unsupported msg_type {mtype}")
    expect = HEADER_SIZE + count * BODY_SIZE
    if len(data) != expect:
        raise ProtocolError(f"size mismatch: got {len(data)}, expected {expect}")
    if chunks == 0 or chunk >= chunks:
        raise ProtocolError(f"bad chunk {chunk}/{chunks}")
    return seq, sim_us, count, chunk, chunks, mtype, ver


def decode_bodies(data: bytes) -> list[tuple[int, int, tuple[float, float, float], tuple[float, float, float, float]]]:
    """Return bodies as (body_id, flags, mj_pos_m, mj_quat_wxyz)."""
    _seq, _t, count, _c, _cs, _mt, _v = decode_header(data)
    out = []
    for i in range(count):
        off = HEADER_SIZE + i * BODY_SIZE
        body_id, flags, px, py, pz, qx, qy, qz, qw = BODY.unpack_from(data, off)
        out.append((body_id, flags, ue_to_mj_pos((px, py, pz)), ue_to_mj_quat((qx, qy, qz, qw))))
    return out


def quat_to_mat(q: tuple[float, float, float, float]):
    """(w, x, y, z) -> 3x3 row-major rotation matrix as a tuple of tuples."""
    w, x, y, z = q
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def _matvec(m, v):
    return tuple(sum(m[r][c] * v[c] for c in range(3)) for r in range(3))


def test_contract(verbose: bool = True) -> bool:
    """Prove the transform is an isometry and round-trips exactly."""
    import math
    import random

    rng = random.Random(20261204)
    worst_rt = 0.0
    worst_iso = 0.0
    for _ in range(2000):
        pos = tuple(rng.uniform(-14, 14) for _ in range(3))
        axis = [rng.gauss(0, 1) for _ in range(3)]
        n = math.sqrt(sum(a * a for a in axis)) or 1.0
        ang = rng.uniform(-math.pi, math.pi)
        s = math.sin(ang / 2) / n
        q = (math.cos(ang / 2), axis[0] * s, axis[1] * s, axis[2] * s)

        # round trip position
        rt = ue_to_mj_pos(mj_to_ue_pos(pos))
        worst_rt = max(worst_rt, max(abs(a - b) for a, b in zip(rt, pos)))

        # round trip rotation: applying the UE quat must invert back
        uq = mj_to_ue_quat(q)
        bq = ue_to_mj_quat(uq)
        worst_rt = max(worst_rt, max(abs(a - b) for a, b in zip(bq, q)))

        # isometry: transform a probe point in body frame both ways
        local = tuple(rng.uniform(-1, 1) for _ in range(3))
        mj_world = tuple(a + b for a, b in zip(pos, _matvec(quat_to_mat(q), local)))

        # UE side: quat arrives as (x, y, z, w); reorder to (w, x, y, z) for the matrix
        uq_xyzw = mj_to_ue_quat(q)
        ue_rot = quat_to_mat((uq_xyzw[3], uq_xyzw[0], uq_xyzw[1], uq_xyzw[2]))
        ue_local = mj_to_ue_pos(local)  # same linear map as a position, metres->cm
        ue_pos_cm = mj_to_ue_pos(pos)
        ue_world = tuple(a + b for a, b in zip(ue_pos_cm, _matvec(ue_rot, ue_local)))
        back = ue_to_mj_pos(ue_world)
        worst_iso = max(worst_iso, max(abs(a - b) for a, b in zip(back, mj_world)))

    ok = worst_rt < 1e-12 and worst_iso < 1e-9
    if verbose:
        print(f"  round-trip max error : {worst_rt:.3e}  (pos m + quat comps)")
        print(f"  isometry max error   : {worst_iso:.3e}  m over 2000 random poses")
        print(f"  contract             : {'PASS' if ok else 'FAIL'}")
    return ok


if __name__ == "__main__":
    print("RMUE protocol v1")
    print(f"  header={HEADER_SIZE}B body={BODY_SIZE}B bodies/chunk={BODIES_PER_CHUNK}")
    test_contract()
    demo = encode_frame(1, 123456, [(1, FLAG_VISIBLE, (1.0, 2.0, 3.0), (1.0, 0.0, 0.0, 0.0))])
    print("  sample packet", len(demo[0]), "B ->", decode_bodies(demo[0]))
