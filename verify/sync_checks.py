"""Physical two-socket L4 and rulebook revival/control checks."""
from pathlib import Path
import sys
import math

import mujoco as mj
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
from practice import Round,STOW,build
from rmuc_field import Field,align,SOCKET_MOUTH,CORE_LIFT
from field_layout import NORMAL,PEG,ORIGINS,FRAME


def sync_check(model,data):
    r=Round(model,data,"stationary")
    f=r.field
    assert f.begin_sync(0)

    def run(keys,n,body=None,load=None):
        for _ in range(n):
            r.control(data,keys|64,STOW)
            if load is not None:
                data.xfrc_applied[body]=load()
            r.advance(data,2)
            r.update(data,keys)

    run(0,340)
    assert f.stage==[f.READY,f.READY] and 44<f.sync_deadline-data.time<=45
    def phases(side,k):
        f.release_cell(data,k-58)
        b=f.cells[k];joint=model.joint(f"field/free{k}")
        q,v=joint.qposadr[0],joint.dofadr[0]
        pin=f.pins[side]
        vector=data.xmat[pin].reshape(3,3)@(PEG[side]-ORIGINS[70+side])
        axis=vector/np.linalg.norm(vector)
        tip=data.xpos[pin]+vector
        start=tip-(-.035+SOCKET_MOUTH)*axis
        data.qpos[q:q+3]=start
        data.qpos[q+3:q+7]=align(NORMAL[k],axis)
        data.qvel[v:v+6]=0.
        mj.mj_forward(model,data)
        desired=start.copy()
        def push():
            return np.r_[np.clip(140*(desired-data.xpos[b])-11*data.qvel[v:v+3]+[0,0,.4*9.81],-15,15),[0,0,0]]
        for i in range(350):
            desired[:]=start-axis*(.135*min(1.,i/250))
            run(0,1,b,push)
            if f.mounted[side]==k: break
        data.xfrc_applied[b]=0.
        assert f.mounted[side]==k,(side,f.depth[side],f.stage[side])
        yield
        core=model.body(f"field/part{52+3*side}").id
        def lift():
            return np.r_[10*data.xmat[core].reshape(3,3)[:,2]+[0,0,.4*9.81],0.,0.,0.]
        for _ in range(180):
            run(0,1,b,lift)
            if f.stage[side]==f.LIFTED: break
        assert f.stage[side]==f.LIFTED
        data.xfrc_applied[b]=0.
        yield
        def flip():
            return np.r_[0.,0.,.4*9.81,.55*(data.xmat[core].reshape(3,3)@(-FRAME[:,1]*(1-2*side)))]
        for _ in range(220):
            run(0,1,b,flip)
            if f.stage[side]==f.FLIPPED: break
        assert f.stage[side]==f.FLIPPED
        data.xfrc_applied[b]=0.
        yield
        def sweep():
            rotation=data.xmat[core].reshape(3,3)
            axis_q=rotation@(FRAME[:,0]*(1-2*side))
            angle=data.qpos[f.axis_q[side][2]]
            speed=data.qvel[f.axis_v[side][2]]
            target=f.q_goal[side]
            torque=np.clip(1.5*(target-angle)-.15*speed+.3*np.clip(angle/(math.pi/6),-1,1),-.65,.65)
            return np.r_[0.,0.,.4*9.81,torque*axis_q]
        for _ in range(650):
            run(0,1,b,sweep)
            if f.stage[side]==f.ALIGNED and f.align_time[side] is not None and data.time-f.align_time[side]>=2.: break
        data.xfrc_applied[b]=0.
        if f.stage[side]!=f.ALIGNED:
            geoms=range(model.body_geomadr[b],model.body_geomadr[b]+model.body_geomnum[b])
            print("sweep contacts",[(model.geom(a).name,model.geom(b).name) for a,b in data.contact.geom if a in geoms or b in geoms],flush=True)
        assert f.stage[side]==f.ALIGNED,(side,data.qpos[f.axis_q[side]],f.q_goal[side])
        yield
        if side: run(Field.TEAM,1);run(0,2)
        run(Field.CONFIRM,1)
        assert f.sync_confirmed[side]
        if not side: assert not f.events
        print("L4 confirmed",side,"angle",round(math.degrees(f.q_goal[side])),"remaining",round(f.sync_deadline-data.time,2),flush=True)
        yield
    mechanisms=[phases(0,58),phases(1,64)]
    for _ in range(5):
        for mechanism in mechanisms:
            next(mechanism)
    assert f.events==[(0,4)]
    run(0,700)
    assert f.sync_owner is None and r.referee.defense[1]==.5 and r.referee.income[1]==40
    assert not f.begin_sync(0)
    assert f.begin_sync(1)
    run(0,340)
    f.sync_deadline=data.time+.008
    run(0,690)
    assert f.events==[(0,4)] and f.sync_owner is None
    assert f.begin_sync(1)
    run(0,340)
    f.sync_step_times[0][2]=data.time-5.01
    run(0,690)
    assert f.events==[(0,4)] and f.sync_owner is None and f.sync_failed
    print("PASS dual physical L4 assembly, 5 second step window, 45 second timeout and one reward",flush=True)


def rule_check(model,data):
    r=Round(model,data,"stationary",True);f=r.field;ref=r.referee
    f.left=420
    assert f.available_level(0)==1
    f.left=240
    assert f.available_level(0)==1
    for level in (1,2,3): f.record_completion(0,level)
    assert f.available_level(0)==4
    ref.hp[0]=0
    f.left=120
    ref.instant_revivals[0]=2
    ref.die(0,data.time)
    assert ref.revive_required[0]==80
    ref.last_tick=data.time
    data.time+=80.01
    ref.update(data)
    assert ref.hp[0]==40 and ref.weak[0] and not ref.can_fire(0)
    assert ref.invulnerable_until[0]-data.time==30
    ref.hp[0]=0
    ref.die(0,data.time)
    cost=ref.revive_cost(0);coins=ref.coins[0]
    assert ref.buy_revive(0,data.time) and ref.coins[0]==coins-cost and ref.hp[0]==400
    data.time+=3.1;ref.update(data)
    assert not ref.weak[0] and ref.can_fire(0)
    ref.zone_control[0]=[0,0];ref.zone_control[1]=[0,0]
    before=ref.control[0];ref.update_control(data,1.)
    assert ref.control[0]-before==4.
    print("PASS timed unlocks, 80-second revive, weakness, paid revive and post/base control rates",flush=True)


if __name__=="__main__":
    m=build(True,(3.8,-4.3,-.09));d=mj.MjData(m)
    rule_check(m,d)
    sync_check(m,d)
