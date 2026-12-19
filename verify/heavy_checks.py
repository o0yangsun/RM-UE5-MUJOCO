"""Validate the new mixed-vehicle scene, turret and physical 42 mm shot."""
from pathlib import Path
import math
import sys

import mujoco as mj
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
import practice as p
import car_control as cc
from heavy_weapon import FIRE,BALL_SPEED,BALL_WIRE_START


def main():
    m=p.build(True,(3.8,-4.3,-.09),"heavy_42mm","engineer_v27")
    d=mj.MjData(m)
    r=p.Round(m,d,"stationary")
    assert r.player.heavy and not r.bot.heavy and r.training_cell is None
    assert len(p.visual_ids(m))==66
    assert m.opt.timestep==.002
    zeros=[0.]*6
    nsub=round(.008/m.opt.timestep)

    def run(key,steps,angles=zeros):
        for _ in range(steps):
            r.control(d,key,angles)
            mj.mj_step(m,d,nstep=nsub)
            mj.mj_kinematics(m,d)
            r.update(d,key)

    run(0,125)
    assert min(r.player.loads)>8.
    initial=d.xpos[r.player.base].copy()
    run(cc.KEY_W,125)
    assert d.xpos[r.player.base,0]-initial[0]>.6
    initial=d.xpos[r.player.base].copy()
    run(cc.KEY_A,125)
    assert d.xpos[r.player.base,1]-initial[1]>.5
    angles=[.55,.2,0.,0.,0.,0.]
    run(0,200,angles)
    assert np.max(np.abs(d.qpos[r.player.joint_q]-np.array(p.HEAVY_HOME)-angles[:2]))<.08
    print("PASS heavy chassis drive, four loaded wheels and independent turret axes")

    # Start a fresh scenario with the opposing engineering vehicle two
    # metres downrange. The projectile is spawned only by the normal key.
    r=p.Round(m,d,"stationary")
    d.qpos[r.bot.q:r.bot.q+2]=[5.8,-4.3]
    mj.mj_forward(m,d)
    run(0,200)
    muzzle=d.site_xpos[r.projectiles.site].copy()
    base_geom=int(m.body_geomadr[r.bot.base])
    target=d.geom_xpos[base_geom].copy()
    delta=target-muzzle
    horizontal=np.linalg.norm(delta[:2])
    yaw=-math.atan2(delta[1],delta[0])
    # Ballistic elevation compensates for gravitational drop at this range.
    pitch=math.atan2(delta[2]+.5*9.81*(horizontal/BALL_SPEED)**2,horizontal)+.035
    aim=[yaw,pitch,0.,0.,0.,0.]
    run(0,180,aim)
    muzzle=d.site_xpos[r.projectiles.site].copy()
    direction=d.site_xmat[r.projectiles.site].reshape(3,3)[:,2].copy()
    run(FIRE,1,aim)
    pool=r.projectiles
    assert pool.shots==1 and r.flags[BALL_WIRE_START]&1
    assert np.linalg.norm(d.xpos[pool.bodies[0]]-muzzle)<.2
    speed=d.qvel[pool.v[0]:pool.v[0]+3].copy()
    assert np.dot(speed,direction)>15.5
    run(0,120,aim)
    print("shot speed",round(float(np.linalg.norm(speed)),2),"hits",pool.hits)
    assert pool.hits==1
    assert not r.flags[BALL_WIRE_START]&1
    run(FIRE,125,aim)
    assert 3<=pool.shots<=5
    r=p.Round(m,d)
    r.update(d,0)
    assert r.projectiles.shots==0 and not r.flags[BALL_WIRE_START]&1
    print("PASS physical 42 mm flight, opponent contact, rate limit and reset")


def opponent_check():
    m=p.build(True,(3.8,-4.3,-.09),"engineer_v27","heavy_42mm")
    d=mj.MjData(m)
    r=p.Round(m,d)
    assert not r.player.heavy and r.bot.heavy and r.training_cell is not None
    assert len(p.visual_ids(m))==54
    for _ in range(125):
        r.control(d,0,p.STOW)
        mj.mj_step(m,d,nstep=2)
        mj.mj_kinematics(m,d)
    assert r.bot.loads.sum()>50
    print("PASS engineering player with heavy robot as opponent")


if __name__=="__main__":
    main()
    opponent_check()
