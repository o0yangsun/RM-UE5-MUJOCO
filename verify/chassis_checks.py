"""Chassis physics, energy ledger, penalty timing and training recovery."""
import math
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
import car_control as cc
import practice as p
from chassis import ChassisPower


def accounting():
    # Constant load on a chassis without a capacitor. 110 W drains 6 J
    # each referee tick. A controller update need not land on that tick.
    for hz in (50,125,200):
        power=ChassisPower(farads=0.)
        power.advance(0.)
        power.demand_w=110.
        for step in range(1,hz+1):
            power.advance(step/hz)
            expected=60.-6.*math.floor(10*step/hz)
            assert abs(power.buffer-expected)<1e-6,(hz,step,power.buffer)
        assert power.trips==1 and abs(power.remaining-5.)<1e-7
        power.advance(5.99)
        assert power.remaining>0 and power.buffer==60 and power.input_w==0
        power.advance(6.001)
        assert not power.remaining
    power=ChassisPower()
    assert power.capacity==864
    power.advance(0)
    power.demand_w=110.
    power.advance(1.)
    assert abs(power.energy-(864.-60/.92))<1e-6
    assert power.buffer==60 and power.input_w==50.
    power.demand_w=8.
    power.advance(1.5)
    assert abs(power.energy-(864.-60/.92+.5*26*.92))<1e-6
    assert power.cap_w<0 and power.input_w==34.
    power.energy=1.
    power.demand_w=110.
    power.advance(1.6)
    assert power.energy==0. and abs(power.buffer-54.92)<1e-6
    print("PASS 10 Hz, 60 J, 5 s lock, energy balance and partial discharge")


def vehicle(heavy):
    names=("engineer_v27","heavy_42mm")
    m=p.build(True,(3.8,-4.3,-.09),names[heavy],names[not heavy])
    d=mj.MjData(m)
    joints=[0.]*6 if heavy else p.STOW

    def run(key,count):
        for _ in range(count):
            r.control(d,key,joints)
            r.advance(d,round(.008/m.opt.timestep))
        assert not d.warning.number.any()

    r=p.Round(m,d,"stationary")
    driver=r.player
    drive=driver.chassis
    power=drive.power
    d.qpos[driver.q+2]+=1.
    mj.mj_forward(m,d)
    run(cc.KEY_W,22)
    assert not driver.loads.any() and not drive.traction.any()
    assert max(abs(drive.speed))>1. and abs(d.qvel[driver.v])<.01
    print("PASS",names[heavy],"airborne wheels spin without drive force")

    r=p.Round(m,d,"stationary")
    driver=r.player
    drive=driver.chassis
    power=drive.power
    run(0,125)
    start=d.xpos[driver.base].copy()
    run(cc.KEY_W|cc.KEY_SPRINT,85)
    speed=d.qvel[driver.v]
    print("sprint m/s",round(speed,2),"energy J",round(power.energy,2),"buffer J",round(power.buffer,2))
    assert speed>1.15 and 0.<power.energy<power.capacity
    assert r.bot.chassis.power.energy==r.bot.chassis.power.capacity
    assert np.all(np.abs(drive.traction)*math.sqrt(2)<=drive.grip+1e-6)
    records={i:(flags,vec) for i,flags,vec,_ in r.referee.records(d)}
    assert records[114][0]&2 and records[114][1][2]<1 and records[115][1][2]==1.
    run(0,1)
    assert d.qvel[driver.v]>.5 and np.any(drive.torque<0)
    run(0,160)
    assert abs(d.qvel[driver.v])<.05
    assert abs(d.xpos[driver.base,1]-start[1])<.18
    charge=power.energy
    run(0,140)
    assert power.energy>charge and power.buffer==60.

    # Force an overload on the meter, then use normal inputs for the
    # entire trip. No brake motor torque is available during power loss.
    power.energy=0.
    power.buffer=.5
    power.phase=.096
    power.excess_j=0.
    power.demand_w=300.
    run(cc.KEY_W,1)
    assert 4.98<power.remaining<=5. and not d.ctrl[driver.wheel_acts].any()
    assert r.referee.can_fire(0) and r.referee.hp[0]>0
    run(cc.KEY_W,620)
    assert power.remaining and not drive.torque.any()
    run(cc.KEY_W,15)
    assert not power.remaining and drive.torque.any()
    before_death=power.energy
    power.buffer=15.
    r.referee.hp[0]=0
    r.referee.die(0,d.time)
    assert power.buffer==60. and power.energy==before_death
    run(cc.KEY_W,2)
    assert not drive.torque.any()
    assert r.referee.buy_revive(0,d.time)
    run(0,2)
    assert power.limit==100. and not drive.sprinting
    run(0,501)
    assert power.limit==50.
    print("PASS brake, recharge, independent cutoff, death reset, paid revive power bonus")

    # Replay the same launch on two ground surfaces. Restore the model
    # before the recovery tests, including when an assertion fails.
    ground=m.geom_bodyid==m.body("rmuc2027_collision_surfaces").id
    original=m.geom_friction[ground,0].copy()
    speeds=[]
    try:
        for mu in (original,.08):
            m.geom_friction[ground,0]=mu
            r=p.Round(m,d,"stationary")
            driver=r.player
            run(0,125)
            run(cc.KEY_W,40)
            speeds.append(float(d.qvel[driver.v]))
    finally:
        m.geom_friction[ground,0]=original
    print("surface test m/s",speeds)
    assert 0.<speeds[1]<.6*speeds[0]
    for competition in (True,False):
        r=p.Round(m,d,"stationary",competition)
        driver=r.player
        q=d.qpos[driver.q+3:driver.q+7]
        mj.mju_mulQuat(q,np.array([math.cos(.88),math.sin(.88),0.,0.]),q.copy())
        d.qpos[driver.q+2]=.45
        mj.mj_forward(m,d)
        run(0,110)
        assert driver.chassis.tipped
        run(cc.KEY_RESCUE,100)
        assert driver.chassis.rescuing!=competition
        if not competition:
            run(cc.KEY_RESCUE,255)
            assert d.xmat[driver.base,6:9]@driver.local_up>.98
            assert not driver.chassis.assist.any()
    print("PASS",names[heavy],"training recovery and competition restriction")


if __name__=="__main__":
    accounting()
    vehicle(False)
    vehicle(True)
