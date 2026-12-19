"""Regression checks for the training profile, independent of Unreal."""
from pathlib import Path
import sys
import time

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bridge"))
import practice
import car_control as cc
import protocol


def check():
    m = practice.build(True, (3.8, -4.3, -.09))
    d = mj.MjData(m)
    ids = practice.visual_ids(m)
    assert len(ids) == 62 and len(set(ids.values())) == 62
    assert cc.decode(cc.encode(cc.KEY_SPAWN|cc.KEY_W,practice.STOW))[0]==cc.KEY_SPAWN|cc.KEY_W
    assert ids[m.body("robot/Link_gripper_down").id] == 16
    assert ids[m.body("bot/base_link").id] == 22
    assert not cc.decode(cc.encode(1, [float("nan")]*6))
    assert not any(m.geom_type == mj.mjtGeom.mjGEOM_PLANE)
    assert (m.geom_type == mj.mjtGeom.mjGEOM_HFIELD).sum() == 2

    def reset():
        mj.mj_resetData(m,d)
        player = practice.Drive(m,"robot/")
        bot = practice.Drive(m,"bot/")
        player.reset_pose(d)
        bot.reset_pose(d)
        d.mocap_quat[:] = [1,0,0,0]
        mj.mj_forward(m,d)
        return player, bot

    def run(key, steps):
        for _ in range(steps):
            player.apply(d,key,practice.STOW)
            bot.auto(d)
            mj.mj_step(m,d,nstep=round(.008/m.opt.timestep))
        mj.mj_kinematics(m,d)
        assert np.isfinite(d.qpos).all()
        assert np.allclose(d.xpos[player.base],d.qpos[:3])

    player, bot = reset()
    d.qpos[2] += 1
    mj.mj_forward(m,d)
    before = d.subtree_com[player.base,2]
    run(cc.KEY_W,25)
    mj.mj_forward(m,d)
    fall = before-d.subtree_com[player.base,2]
    print("drop(m)",fall)
    assert .19 < fall < .21 and not player.loads.any()
    for key in [0,cc.KEY_A,cc.KEY_D,cc.KEY_Q,cc.KEY_W,cc.KEY_W|cc.KEY_SPRINT,64]:
        player, bot = reset()
        run(0,125)
        assert min(player.loads) > 10
        a = d.qpos[:3].copy()
        yaw = player._yaw(d.qpos[3:7])
        start = time.perf_counter()
        run(key,125)
        dt = time.perf_counter()-start
        delta = d.qpos[:3] - a
        angle = np.degrees(player._yaw(d.qpos[3:7])-yaw)
        print(f"keys={key:2d} delta={delta.round(4)} yaw={angle:.2f} deg wall={dt:.3f}s")
        assert d.qpos[bot.q] > 7.6
        assert m.nmocap == 19 and m.neq==14
        if key == 0:
            assert np.linalg.norm(delta) < .002
        if key in (cc.KEY_A,cc.KEY_D):
            assert abs(angle)<3 and abs(delta[1])>.6
        if key == cc.KEY_W:
            assert delta[0]>.65
            normal_distance=delta[0]
        if key == cc.KEY_W|cc.KEY_SPRINT:
            assert delta[0]>normal_distance*1.4
        if key == cc.KEY_Q:
            assert angle>80
        if key == 64:
            assert d.joint("robot/Joint_gripper_up").qpos[0] > .025
    packets = protocol.encode_frame(1,2000000,[(v,1,d.xpos[i],d.xquat[i]) for i,v in ids.items()])
    assert len(packets)==2 and sum(len(protocol.decode_bodies(x)) for x in packets)==62
    print("PASS",m.ngeom,"geoms",sum(map(len,packets)),"bytes")


if __name__ == "__main__":
    check()
