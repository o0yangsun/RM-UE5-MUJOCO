"""Operator-input regression for free contact, slipping and both V27 trays."""
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
import practice as p
from drills import Drill
import car_control as cc
from field_layout import TRAIN_CELL
from rmuc_field import CELL_CONTACTS


def check_tray(m,side):
    d=mj.MjData(m)
    r=p.Round(m,d,"stationary")
    c=r.training_cell
    drv=r.player
    task=Drill("store")
    r.field.started=d.time
    tray=m.geom("robot/store_"+side+"_tray").id
    right=side=="right"
    # Initial pose above this tray. From here, use only the six position
    # actuators and normal gripper controls, including empty-hand retreat.
    angles=np.array([-1.433493,-.059019,2.23351,1.676809,1.484373,-.77905]
                    if right else [.437534,.03386,2.330212,1.630452,1.533607,-.780814])
    for _ in range(100):
        r.control(d,0,p.STOW)
        r.advance(d,2)
    d.qpos[drv.joint_q]=d.ctrl[drv.arm_acts]=angles
    mj.mj_forward(m,d)
    v=m.jnt_dofadr[m.actuator_trnid[drv.arm_acts,0]]
    a=np.empty((3,m.nv))
    b=np.empty_like(a)

    def move(z,n,keys=0):
        for _ in range(n):
            T=d.geom_xmat[tray].reshape(3,3)
            goal=d.geom_xpos[tray]+T[:,2]*z
            R=d.xmat[c.wrist].reshape(3,3)
            center=d.xpos[c.wrist]+R@p.TRAIN_OFFSET
            axis=R[:,2]
            mj.mj_jac(m,d,a,b,center,c.wrist)
            jac=np.vstack([5*a[:,v],np.cross(b[:,v].T,axis).T])
            err=np.r_[5*(goal-center),T[:,2]-axis]
            delta=np.linalg.solve(jac.T@jac+.02*np.eye(6),jac.T@err)
            actual=d.qpos[drv.joint_q]
            angles[:]=np.clip(angles+np.clip(.07*delta,-.006,.006),actual-.08,actual+.08)
            r.control(d,keys,angles)
            r.advance(d,2)
            task.update(r,d.time)
            assert not d.eq_active[c.weld] and not d.warning.number.any()
        return T.T@(d.xpos[c.body]-d.geom_xpos[tray])

    move(.185,160)
    assert c.spawn(d,0.,right)
    move(.185,75)
    assert c.held and r.handling.pressure>10.
    for z in np.linspace(.185,.092,30):
        move(z,13)
    move(.092,80)
    move(.09,100,64)
    assert not c.held and r.handling.slots[int(right)]==TRAIN_CELL
    for z in np.linspace(.09,.21,30):
        move(z,12,64)
    resting=move(.21,80,64)
    assert task.status==2 and task.elapsed<90
    assert r.handling.slots[int(right)]==TRAIN_CELL and abs(resting[2]-.081)<.004
    assert r.handling.flags() & (8<<int(right))
    move(.21,1,cc.KEY_SPAWN|64)
    assert not c.held and r.handling.slots[int(right)]==TRAIN_CELL
    for z in np.linspace(.21,.086,30):
        move(z,12,64)
    move(.09,100)
    assert c.held
    for z in np.linspace(.09,.20,28):
        move(z,14)
    high=move(.20,50)
    assert high[2]-resting[2]>.095 and c.held and r.handling.slots==[None,None]
    print("PASS",side,"rest / retrieved height mm",round(resting[2]*1000,1),round(high[2]*1000,1))


def check_grip(m):
    d=mj.MjData(m)
    r=p.Round(m,d,"stationary")
    c=r.training_cell
    angles=[.65,.15,1.3,.5,0.,-1.5708]

    def run(key,n):
        for _ in range(n):
            r.control(d,key,angles)
            r.advance(d,2)
            assert not d.warning.number.any() and not d.eq_active[c.weld]

    run(0,300)
    for key in (0,cc.KEY_GENTLE):
        assert c.spawn(d,0.,False)
        assert np.all(m.geom_conaffinity[c.geoms]==CELL_CONTACTS)
        run(key,50)
        assert c.held
        load=r.handling.pressure
        for _ in range(30):
            d.xfrc_applied[c.body,:3]=22*d.xmat[c.wrist].reshape(3,3)[:,1]
            run(key,1)
        d.xfrc_applied[c.body]=0.
        run(key,44)
        R=d.xmat[c.wrist].reshape(3,3)
        err=np.linalg.norm(d.xpos[c.body]-d.xpos[c.wrist]-R@p.TRAIN_OFFSET)
        if key:
            assert not c.held and err>.15 and load<12
        else:
            assert c.held and err<.006 and load>20
        print("PASS 22 N pull, weaker pad force N",round(load,1),"held",c.held)
    run(cc.KEY_SPAWN,1)
    run(0,75)
    assert c.held and (r.handling.flags()&7)==3
    height=d.xpos[c.body,2]
    run(64,100)
    assert not c.held and d.xpos[c.body,2]<height-.12
    assert np.all(m.geom_conaffinity[c.geoms]==CELL_CONTACTS)
    print("PASS free drop and continuous collision response")


def check_ground_pickup(m):
    # Detached rack cell, lying sideways. After initialization all motion
    # is driven by the normal arm actuators. Withdraw before approaching.
    d=mj.MjData(m)
    r=p.Round(m,d,"stationary")
    c=r.training_cell
    drv=r.player
    for _ in range(100):
        r.control(d,0,p.STOW)
        r.advance(d,2)
    angles=np.array([.07291,-.97487,1.44675,-3.14,-.67062,-.8631])
    d.qpos[drv.joint_q]=d.ctrl[drv.arm_acts]=angles
    for j in c.finger_joints:
        d.qpos[j.qposadr[0]]=.04
    d.ctrl[drv.grip]=.04
    mj.mj_forward(m,d)
    R=d.xmat[c.wrist].reshape(3,3).copy()
    start=d.xpos[c.wrist]+R@p.TRAIN_OFFSET
    body=r.field.cells[58]
    q=m.joint("field/free58").qposadr[0]
    r.field.release_cell(d,0)
    d.qpos[q:q+3]=start
    d.qpos[q+3:q+7]=p.align(p.NORMAL[58],R[:,2])
    mj.mj_forward(m,d)
    v=m.jnt_dofadr[m.actuator_trnid[drv.arm_acts,0]]
    J=np.empty((3,m.nv))
    W=np.empty_like(J)

    def move(height,steps,key):
        goal=start+np.array([0,0,height])
        for _ in range(steps):
            T=d.xmat[c.wrist].reshape(3,3)
            center=d.xpos[c.wrist]+T@p.TRAIN_OFFSET
            mj.mj_jac(m,d,J,W,center,c.wrist)
            A=np.vstack([5*J[:,v],W[:,v]])
            err=np.r_[5*(goal-center),np.cross(T.T,R.T).sum(0)*.5]
            delta=np.linalg.solve(A.T@A+.02*np.eye(6),A.T@err)
            actual=d.qpos[drv.joint_q]
            angles[:]=np.clip(angles+np.clip(.09*delta,-.005,.005),actual-.08,actual+.08)
            r.control(d,key,angles)
            r.advance(d,2)
            assert not d.warning.number.any() and not d.eq_active[c.weld]
        return center

    move(0,100,64)
    above=move(.1,180,64)
    ground=d.xpos[body,2]
    assert above[2]-ground>.075 and r.handling.grasp is None
    move(0,180,64)
    move(0,125,0)
    assert r.handling.grasp==58 and not c.visible
    move(.15,220,0)
    lift=d.xpos[body,2]-ground
    assert r.handling.grasp==58 and lift>.12 and r.field.count==[5,6]
    print("PASS ground pickup, rack cell 58 lifted mm",round(lift*1000,1))


if __name__=="__main__":
    model=p.build(True)
    check_grip(model)
    check_ground_pickup(model)
    for side in ("left","right"):
        check_tray(model,side)
