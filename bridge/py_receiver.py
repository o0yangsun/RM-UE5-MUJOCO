"""Reference RMUE v1 receiver: reassembles frames, measures loss, jitter and error.

This is the executable specification the Unreal side mirrors.  Run it on the same
machine as the publisher to get loopback numbers, or on another host to check the
network path before wiring up Unreal.
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import protocol as P  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=45100)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--truth", type=Path, default=None, help="compare against publisher ground truth")
    ap.add_argument("--json-out", type=Path, default=None)
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    sock.bind((args.host, args.port))
    sock.settimeout(0.5)

    pending: dict[int, dict[int, list]] = {}
    done: list[tuple[int, int, list]] = []  # (seq, sim_us, bodies)
    bad = 0
    packets = 0
    bytes_in = 0
    first_t = last_t = None
    arrival: list[float] = []

    t_end = time.perf_counter() + args.seconds
    while time.perf_counter() < t_end:
        try:
            data, _addr = sock.recvfrom(65535)
        except socket.timeout:
            continue
        packets += 1
        bytes_in += len(data)
        now = time.perf_counter()
        try:
            seq, sim_us, _count, chunk, chunks, _mt, _v = P.decode_header(data)
            bodies = P.decode_bodies(data)
        except P.ProtocolError:
            bad += 1
            continue
        arrival.append(now)
        pending.setdefault(seq, {})[chunk] = bodies
        got = pending[seq]
        if len(got) == chunks:
            merged = [b for c in range(chunks) for b in got[c]]
            done.append((seq, sim_us, merged))
            del pending[seq]
        if first_t is None:
            first_t = now
        last_t = now
        if len(pending) > 64:  # never completed: drop oldest
            for k in sorted(pending)[:32]:
                del pending[k]
                bad += 1

    sock.close()

    if not done:
        print("no complete frame received")
        return 1

    seqs = [d[0] for d in done]
    expected = seqs[-1] - seqs[0] + 1
    lost = expected - len(seqs)
    span = done[-1][1] - done[0][1]
    wall = (last_t - first_t) if first_t and last_t else 0.0

    gaps = [b - a for a, b in zip(arrival, arrival[1:])]
    gaps.sort()
    p50 = gaps[len(gaps) // 2] if gaps else 0.0
    p99 = gaps[int(len(gaps) * 0.99) - 1] if len(gaps) > 100 else (gaps[-1] if gaps else 0.0)

    body_count = max(len(d[2]) for d in done)
    result = {
        "packets": packets,
        "bytes": bytes_in,
        "frames": len(done),
        "bodies_per_frame": body_count,
        "seq_range": [seqs[0], seqs[-1]],
        "lost_frames": lost,
        "loss_pct": round(100.0 * lost / expected, 3) if expected else 0.0,
        "bad_packets": bad,
        "sim_span_s": round(span / 1e6, 3),
        "wall_span_s": round(wall, 3),
        "frame_rate_hz": round(len(done) / wall, 1) if wall > 0 else None,
        "realtime_x": round((span / 1e6) / wall, 2) if wall > 0 else None,
        "inter_arrival_p50_ms": round(p50 * 1e3, 2),
        "inter_arrival_p99_ms": round(p99 * 1e3, 2),
        "wire_bytes_per_body_frame": P.BODY_SIZE,
    }

    if args.truth and args.truth.exists():
        truth = json.loads(args.truth.read_text(encoding="utf-8"))
        tmap = {b["id"]: b for b in truth["bodies"]}
        last = done[-1][2]
        err_p = err_q = 0.0
        for body_id, _flags, pos, quat in last:
            if body_id not in tmap:
                continue
            t = tmap[body_id]
            err_p = max(err_p, max(abs(a - b) for a, b in zip(pos, t["pos_m"])))
            # quaternion sign ambiguity: compare against both q and -q
            d1 = max(abs(a - b) for a, b in zip(quat, t["quat_wxyz"]))
            d2 = max(abs(a + b) for a, b in zip(quat, t["quat_wxyz"]))
            err_q = max(err_q, min(d1, d2))
        result["decode_max_pos_err_m"] = f"{err_p:.3e}"
        result["decode_max_quat_err"] = f"{err_q:.3e}"
        result["truth_bodies"] = len(tmap)
        result["decoded_bodies"] = len(last)

    for k, v in result.items():
        print(f"{k:28} {v}")
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(f"-> {args.json_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
