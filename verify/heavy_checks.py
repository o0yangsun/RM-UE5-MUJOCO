"""Validate the new mixed-vehicle scene, turret and physical 42 mm shot."""
from pathlib import Path
import math
import sys

import mujoco as mj
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
import practice as p
from drills import Drill
import car_control as cc
from heavy_weapon import FIRE,BALL_SPEED,BALL_WIRE_START


def referee_check(r,d):
    """Exercise invalid faces, cooldown, shielding, control and time-up result."""
    referee=r.referee
    target=r.player.model.geom("bot/armor0").id
    normal=d.geom_xmat[target].reshape(3,3)[:,0]
    face=d.geom_xpos[target]+normal*.009
    referee.fired(0,d.time)
    assert not referee.strike(d,0,target,-normal*7.,face)
    assert not referee.strike(d,0,target,normal*16.,face)
    assert not referee.strike(d,0,target,-normal*16.,face-normal*.018)
    assert referee.strike(d,0,target,-normal*16.,face)
    assert not referee.strike(d,0,target,-normal*16.,face)
    assert referee.hp[1]==200
    base=r.player.model.geom("field/basearmor0_0").id
    normal=d.geom_xmat[base].reshape(3,3)[:,0]
    face=d.geom_xpos[base]+normal*.006
    assert not referee.strike(d,0,base,-normal*16.,face)
    r.field.base[0]=1.
    referee.post_owner[1]=0
    referee.zone_control[0][1]=0
    assert referee.strike(d,0,base,-normal*16.,face)
    assert referee.base_hp[1]==9800
    r.field.level[0]=3
    r.field.record_completion(0,3)
    referee.update(d)
    assert referee.max_hp[1]==400 and referee.defense[1]==.25 and referee.income[1]==20
    r.field.started=d.time-420
    r.field.left=0
    referee.update(d)
    assert referee.result==0 and referee.damage[0]==400
    print("PASS referee face, speed and cooldown gates, base shield and time-up scoring")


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
            r.advance(d,nsub)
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
    target=r.referee.aim_target(d,1,muzzle).copy()
    for _ in range(3):
        muzzle=d.site_xpos[r.projectiles.site].copy()
        delta=target-muzzle
        horizontal=np.linalg.norm(delta[:2])
        yaw=-math.atan2(delta[1],delta[0])
        pitch=math.atan2(delta[2]+.5*9.81*(horizontal/BALL_SPEED)**2,horizontal)+.035
        aim=[yaw,pitch,0.,0.,0.,0.]
        run(0,120,aim)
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
    assert r.referee.hp==[600,200] and r.referee.damage==[200,0]
    assert not r.flags[BALL_WIRE_START]&1
    run(FIRE,125,aim)
    task=Drill('hits')
    task.update(r,d.time)
    assert task.status==2 and task.elapsed<60
    assert 2<=pool.shots<=5 and r.referee.kills[0]==1 and r.referee.hp[1]==0
    r=p.Round(m,d)
    r.update(d,0)
    assert r.projectiles.shots==0 and not r.flags[BALL_WIRE_START]&1
    print("PASS physical 42 mm flight, opponent contact, rate limit and reset")
    referee_check(r,d)


def opponent_check():
    m=p.build(True,(3.8,-4.3,-.09),"engineer_v27","heavy_42mm")
    d=mj.MjData(m)
    r=p.Round(m,d)
    assert not r.player.heavy and r.bot.heavy and r.training_cell is not None
    assert len(p.visual_ids(m))==66
    for _ in range(125):
        r.control(d,0,p.STOW)
        r.advance(d,round(.008/m.opt.timestep))
    assert r.bot.loads.sum()>50
    print("PASS engineering player with heavy robot as opponent")


if __name__=="__main__":
    main()
    opponent_check()
