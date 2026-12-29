"""Publish MuJoCo body poses as RMUE v1 UDP datagrams.

Runs the physics locally and streams every non-world body, so Unreal only has to
apply transforms.  Static scene geometry is *not* streamed: it is fused at
compile time and shipped to Unreal once as a GLB (see tools/export_scene.py).
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import protocol as P  # noqa: E402


def load_scene(arena: Path, robot: Path | None, position: tuple[float, float, float], prefix: str):
    spec = mujoco.MjSpec.from_file(str(arena.resolve()))
    if robot is not None:
        child = mujoco.MjSpec.from_file(str(robot.resolve()))
        frame = spec.worldbody.add_frame()
        frame.pos = position
        spec.attach(child, prefix=prefix, frame=frame)
    # 场地 MJCF 是 timestep=0.002，会盖掉机器人调好的 0.001；
    # 2ms 下 4 轮接触会剧烈抖动（实测角速度在 ±1.9 之间乱跳），这里强制回到 1ms。
    spec.option.timestep = 0.001
    return spec.compile()


def movable_bodies(model: mujoco.MjModel) -> list[int]:
    """Bodies that can actually move: world is index 0, weld groups are fused away."""
    return [i for i in range(1, model.nbody)]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mjcf", type=Path, default=Path("arena/model.xml"))
    ap.add_argument("--robot", type=Path, default=None)
    ap.add_argument("--position", type=float, nargs=3, default=(0.0, 0.0, 1.2))
    ap.add_argument("--prefix", default="robot/")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=45100)
    ap.add_argument("--hz", type=float, default=500.0)
    ap.add_argument("--seconds", type=float, default=0.0, help="0 = run until Ctrl-C")
    ap.add_argument("--manifest", type=Path, default=Path("bridge/bodies.json"))
    ap.add_argument("--truth", type=Path, default=None, help="write last frame as JSON for verification")
    ap.add_argument("--pose", default=None,
                    help="逗号分隔的关节目标角（按 Joint_1..Joint_6 顺序，弧度）；给收纳/展开用")
    ap.add_argument("--control-port", type=int, default=0,
                    help=">0 时在该 UDP 端口收键盘控制包（底盘 + 机械臂）")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--practice", action="store_true", help="two-car training on collision proxies")
    ap.add_argument("--control-bind", default="127.0.0.1")
    ap.add_argument("--controller-config", type=Path, help="read-only Feetech seven-axis controller")
    ap.add_argument("--player-vehicle",default="engineer_v27")
    ap.add_argument("--opponent-vehicle",default="engineer_v27")
    ap.add_argument("--review",type=Path)
    ap.add_argument("--drill",choices=("free","store","assemble","hits"),default="free")
    ap.add_argument("--opponent-mode",choices=("patrol","stationary","sparring"),default="patrol")
    ap.add_argument("--competition",action="store_true",help="enforce competition core level unlock timing")
    args = ap.parse_args()

    training = None
    if args.practice:
        import practice
        from drills import Drill
        from review import Recorder
        recorder=Recorder(args.review) if args.review else None
        if args.drill!="free" and (args.player_vehicle=="heavy_42mm")!=(args.drill=="hits"):
            ap.error("Incompatible drill and player vehicle")
        drill=Drill(args.drill) if args.drill!="free" else None
        if not args.control_port or args.hz != 125 or args.prefix != "robot/":
            ap.error("practice requires --control-port and --hz 125 with default prefix")
        model = practice.build(True,(3.8,-4.3,-.09),args.player_vehicle,args.opponent_vehicle)
        args.pose = None if practice.is_heavy(model,"robot/") else ",".join(map(str, practice.STOW))
        if args.controller_config and practice.is_heavy(model,"robot/"):
            ap.error("The six-axis Feetech controller is for the engineering arm. Select keyboard for the heavy vehicle.")
    else:
        model = load_scene(args.mjcf, args.robot, tuple(args.position), args.prefix)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    if args.pose:
        targets = [float(x) for x in args.pose.split(",")]
        applied = []
        for k, val in enumerate(targets):
            jname = f"Joint_{k + 1}"
            # 机器人是 attach 进来的，关节名会带 prefix（robot/Joint_1），两种都试
            jid = -1
            for cand in (jname, f"{args.prefix}{jname}"):
                jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, cand)
                if jid >= 0:
                    break
            if jid < 0:
                print(f"  ! 找不到关节 {jname}（也试了 {args.prefix}{jname}）")
                continue
            for a in range(model.nu):
                if model.actuator_trnid[a][0] == jid:
                    data.ctrl[a] = val
                    applied.append((jname, round(val, 3)))
        if not args.quiet:
            print(f"pose applied: {applied}")
        init_joints = [float(x) for x in args.pose.split(",")] + [0.0] * (6 - len(targets))
    else:
        init_joints = [float(data.ctrl[a]) for a in range(min(6, model.nu))] + [0.0] * 6

    car = None
    rx_pkts = 0
    last_rx_report = 0
    ctrl_sock = None
    cur_keys = 0
    cur_joints = init_joints[:6]
    if args.control_port > 0:
        import car_control as CC

        if args.practice:
            training = practice.Round(model,data,args.opponent_mode,args.competition)
            car = training.player
            if car.heavy: cur_joints=[0.]*6
        else:
            car = CC.CarController(model, args.prefix)
        car.joints = list(cur_joints)
        ctrl_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        ctrl_sock.bind((args.control_bind, args.control_port))
        ctrl_sock.setblocking(False)
        if not args.quiet:
            print(f"control in :{args.control_port} (W/S 前后, A/D 平移辅助, Q/E 转向)")

    wire = practice.visual_ids(model) if args.practice else {i:i for i in movable_bodies(model)}
    bodies = list(wire)
    names = {
        i: (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i) or f"body{i}") for i in bodies
    }
    args.manifest.parent.mkdir(parents=True, exist_ok=True)
    args.manifest.write_text(
        json.dumps(
            {
                "protocol": "RMUE/1",
                "nbody": int(model.nbody),
                "nq": int(model.nq),
                "timestep_s": float(model.opt.timestep),
                "bodies": [{"id": wire[i], "name": names[i]} for i in bodies],
            },
            indent=2,
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
    dst = (args.host, args.port)

    nsub = max(1, int(round(1.0 / (args.hz * model.opt.timestep))))
    period = nsub * model.opt.timestep
    seq = 0
    sent_bytes = 0
    sent_pkts = 0
    frames = 0
    t0 = time.perf_counter()
    deadline = t0
    last = None
    last_command = last_stats = t0
    last_sim = 0.
    last_grip = 0
    reset_down = False
    flags = {}
    controller = None
    if args.controller_config:
        if not training:
            ap.error("--controller-config requires --practice")
        from feetech_input import Controller
        controller = Controller(args.controller_config, practice.STOW)
    hardware_joints = list(cur_joints)
    hardware_live = False

    if not args.quiet:
        print(f"bodies={len(bodies)} ({', '.join(names[i] for i in bodies[:8])}"
              f"{'...' if len(bodies) > 8 else ''})")
        print(f"rate={1/period:.1f} Hz  substeps/frame={nsub}  -> {args.host}:{args.port}")
        print(f"manifest -> {args.manifest}")

    try:
        while True:
            if ctrl_sock is not None:
                got = None
                order_pulses = 0
                for _ in range(64):
                    try:
                        pkt, _ = ctrl_sock.recvfrom(256)
                    except BlockingIOError:
                        break
                    decoded = CC.decode(pkt)
                    if decoded:
                        rx_pkts += 1
                        got = decoded
                        order_pulses |= decoded[0]&((1<<22)|(1<<23))
                if got:
                    cur_keys, cur_joints = got
                    cur_keys |= order_pulses
                    last_command = time.perf_counter()
                    last_grip = cur_keys & 64
                elif time.perf_counter() - last_command > .2:
                    cur_keys = last_grip
                if training:
                    # Starting a timed storage drill with P must start the clock
                    # even when the chassis never leaves the spawn point.
                    if training.field.started is None and ((drill and cur_keys&CC.KEY_SPAWN)
                            or (args.competition and training.player.heavy and cur_keys&(1<<22))):
                        cur_keys |= training.field.START
                    resetting = bool(cur_keys & 128)
                    if resetting and not reset_down:
                        training = practice.Round(model,data,args.opponent_mode,args.competition)
                        drill=Drill(args.drill) if args.drill!='free' else None
                        car = training.player
                    reset_down = resetting
                    if resetting:
                        last_grip = 0
                        cur_keys, cur_joints = 128, [0.]*6 if training.player.heavy else practice.STOW
                    if controller:
                        targets = None if resetting else controller.targets()
                        hardware_live = targets is not None
                        if targets:
                            desired, _encoder_grip = targets
                            desired = [max(lo,min(hi,x)) if limited else x
                                       for x,(lo,hi),limited in zip(desired,
                                       model.actuator_ctrlrange[car.arm_acts],model.actuator_ctrllimited[car.arm_acts])]
                            hardware_joints = [old+max(-.018,min(.018,new-old))
                                               for old,new in zip(hardware_joints,desired)]
                        elif resetting:
                            hardware_joints = list(practice.STOW)
                        training.control(data, cur_keys, hardware_joints,
                                         time.perf_counter()-last_command <= .2)
                    else:
                        training.control(data, cur_keys, cur_joints,time.perf_counter()-last_command <= .2)
                else:
                    car.apply(data, cur_keys, cur_joints)
                if rx_pkts != last_rx_report:
                    last_rx_report = rx_pkts
                    if rx_pkts % 200 == 0:
                        print(f"[ctrl] rx={rx_pkts} keys={cur_keys:06b}", file=sys.stderr, flush=True)

            if training:
                training.advance(data,nsub)
            else:
                mujoco.mj_step(model,data,nstep=nsub)
                mujoco.mj_kinematics(model,data)
            if training:
                training.update(data, cur_keys)
                flags = training.flags
                if controller:
                    flags[44] |= 8192 | (int(hardware_live)<<12)
            seq += 1
            frames += 1

            payload = []
            for i in bodies:
                payload.append(
                    (wire[i], flags.get(wire[i], P.FLAG_VISIBLE), tuple(data.xpos[i]), tuple(data.xquat[i]))
                )
            if training:
                payload.extend(training.referee.records(data))
                if drill:
                    drill.update(training,data.time)
                    payload.append(drill.record())
                if recorder:
                    recorder.sample(training,data,drill)
            last = payload
            for pkt in P.encode_frame(seq, int(round(data.time * 1e6)), payload):
                try:
                    sent_bytes += sock.sendto(pkt, dst)
                    sent_pkts += 1
                except OSError:
                    pass

            if args.seconds > 0 and data.time >= args.seconds:
                break
            if not args.quiet and time.perf_counter() - last_stats >= 5:
                now = time.perf_counter()
                print(f"[stats] sim={data.time:.3f} realtime={(data.time-last_sim)/(now-last_stats):.3f} "
                      f"rx={rx_pkts} contacts={data.ncon}", flush=True)
                last_sim, last_stats = data.time, now
            deadline += period
            delay = deadline - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            elif delay < -.05:
                deadline = time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        if controller:
            controller.close()
        sock.close()
        if ctrl_sock:
            ctrl_sock.close()

    wall = time.perf_counter() - t0
    if not args.quiet:
        print(
            f"frames={frames} packets={sent_pkts} bytes={sent_bytes} "
            f"wall={wall:.2f}s sim={data.time:.3f}s "
            f"rate={frames / wall:.1f} Hz realtime_x={data.time / wall:.2f}"
        )
    if args.truth and last is not None:
        args.truth.parent.mkdir(parents=True, exist_ok=True)
        args.truth.write_text(
            json.dumps(
                {
                    "seq": seq,
                    "sim_us": int(round(data.time * 1e6)),
                    "bodies": [
                        {"id": i, "pos_m": list(p), "quat_wxyz": list(q)} for i, _f, p, q in last
                    ],
                },
                indent=2,
            ),
            encoding="utf-8",
        )
        if not args.quiet:
            print(f"truth -> {args.truth}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
