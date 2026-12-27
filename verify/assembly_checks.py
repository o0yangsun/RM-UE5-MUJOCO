"""Exercise the physical insert, load-driven joints and confirmation state machine."""
from pathlib import Path
import math
import sys

import mujoco as mj
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
from practice import Round,STOW,build
from field_layout import NORMAL,ORIGINS,PEG,TRAIN_CELL,FRAME
from rmuc_field import Field,align,SOCKET_MOUTH,CORE_LIFT,Q_GOAL


def main(cases=((0,1,TRAIN_CELL),(1,2,61),(0,3,TRAIN_CELL))):
    m=build(True,(3.8,-4.3,-.09))
    d=mj.MjData(m)
    for side,level,cell in cases:
        r=Round(m,d,"stationary")
        f=r.field
        body=f.cells[cell]
        joint=m.joint(f"field/free{cell}")
        q,v=joint.qposadr[0],joint.dofadr[0]
        pin=f.pins[side]
        pin_vector=PEG[side]-ORIGINS[70+side]

        def run(keys,n,load=None):
            for _ in range(n):
                r.control(d,keys|64,STOW)
                if load is not None:
                    d.xfrc_applied[body]=load()
                mj.mj_step(m,d,nstep=2)
                mj.mj_kinematics(m,d)
                r.update(d,keys)

        def geometry():
            rotation=d.xmat[pin].reshape(3,3)
            axis=rotation@pin_vector
            return d.xpos[pin]+axis,axis/np.linalg.norm(axis)

        def start_pose(depth,wrong=False):
            tip,axis=geometry()
            if wrong:
                axis=-axis
            d.qpos[q:q+3]=tip-(depth+SOCKET_MOUTH)*axis
            d.qpos[q+3:q+7]=align(NORMAL[cell],axis)
            d.qvel[v:v+6]=0.
            mj.mj_forward(m,d)

        if side:
            run(Field.TEAM,1)
        for _ in range(level-1):
            run(Field.CORE|32768,1); run(0,2)
        if level==1:
            run(Field.CORE,1)
        run(0,340)
        assert f.level[side]==level and f.stage[side]==f.READY
        if cell==TRAIN_CELL:
            d.eq_active[r.training_cell.park]=0
            r.training_cell.visible=True
        else:
            f.release_cell(d,cell-58)
        # Probe the actual contacts at the entrance. A centered insertion
        # has clearance along the bore, an offset one strikes the shell.
        if level==1:
            def touches_pin():
                pin_geoms={m.geom(f"field/assembly{part}{side}").id for part in ("pin","tip")}
                return any((a in pin_geoms and m.geom_bodyid[b]==body) or
                           (b in pin_geoms and m.geom_bodyid[a]==body) for a,b in d.contact.geom)
            for depth in np.linspace(0,.095,20):
                start_pose(depth)
                assert not touches_pin(),depth
            start_pose(.022)
            _,axis=geometry()
            lateral=np.cross(axis,[0.,0.,1.])
            d.qpos[q:q+3]+=.019*lateral/np.linalg.norm(lateral)
            mj.mj_forward(m,d)
            assert touches_pin()
            assert not d.eq_active[f.mounts[side][cell]]
            print("PASS clear 95 mm bore, 19 mm lateral offset hits rim")
        # Closed-end-first and shallow inserts must never pass.
        start_pose(.015,True)
        run(Field.CONFIRM,2,lambda:np.r_[0.,0.,.4*9.81,0.,0.,0.])
        assert f.mounted[side] is None and f.completed[side]==0
        def insert():
            start_pose(-.035)
            desired=d.qpos[q:q+3].copy()
            initial=desired.copy()
            _,axis=geometry()
            def advance():
                force=140*(desired-d.xpos[body])-11*d.qvel[v:v+3]+[0,0,.4*9.81]
                return np.r_[np.clip(force,-15,15),[0.,0.,0.]]
            # The isolated free cell translates over the pin under a bounded
            # applied force; there are no pose writes during insertion.
            for i in range(350):
                desired[:]=initial-axis*(.135*min(1.,i/250))
                run(0,1,advance)
                if f.mounted[side] is not None:
                    break
            d.xfrc_applied[body]=0.
            print("seat",side,level,"depth mm",round(1000*f.depth[side],2))
            assert f.mounted[side]==cell and f.stage[side]==f.INSERTED
        insert()
        if level==1:
            # A sustained outward load over 10 N must release the magnetic
            # seat, cancel the attempt, and permit a fresh insertion.
            _,axis=geometry()
            run(0,40,lambda:np.r_[16*axis+[0,0,.4*9.81],0.,0.,0.])
            assert f.mounted[side] is None and f.completed[side]==0
            d.xfrc_applied[body]=0.
            run(0,200)
            insert()
        if level>1:
            run(Field.CONFIRM,1); run(0,2)
            assert f.completed[side]==0
            def lift():
                normal=d.xmat[m.body(f"field/part{52+3*side}").id].reshape(3,3)[:,2]
                return np.r_[10.*normal+[0,0,.4*9.81],0.,0.,0.]
            for i in range(180):
                run(0,1,lift)
                if f.stage[side]==f.LIFTED:
                    break
            d.xfrc_applied[body]=0.
            assert f.stage[side]==f.LIFTED, (f.stage[side],d.qpos[f.axis_q[side]])
        if level==3:
            base=m.body(f"field/part{52+3*side}").id
            def flip():
                R=d.xmat[base].reshape(3,3)
                axis=R@(-FRAME[:,1]*(1-2*side))
                return np.r_[0.,0.,.4*9.81,.55*axis]
            for i in range(200):
                run(0,1,flip)
                if f.stage[side]==f.FLIPPED:
                    break
            d.xfrc_applied[body]=0.
            assert f.stage[side]==f.FLIPPED,(f.stage[side],d.qpos[f.axis_q[side]])
            def sweep():
                R=d.xmat[base].reshape(3,3)
                axis=R@(FRAME[:,0]*(1-2*side))
                q_angle=d.qpos[f.axis_q[side][2]]
                speed=d.qvel[f.axis_v[side][2]]
                torque=np.clip(1.5*(Q_GOAL-q_angle)-.15*speed+.27,-.65,.65)
                return np.r_[0.,0.,.4*9.81,torque*axis]
            run(0,400,sweep)
            d.xfrc_applied[body]=0.
            assert f.stage[side]==f.ALIGNED,(f.stage[side],d.qpos[f.axis_q[side]])
        print("axes",np.round(d.qpos[f.axis_q[side]],4))
        run(0,125)
        run(Field.CONFIRM,1)
        assert f.stage[side]==f.RECOVERING and f.completed[side]==1
        run(0,680)
        assert f.stage[side]==f.SUCCESS and f.mounted[side] is None
        run(Field.CONFIRM,2)
        assert f.completed[side]==1
        if cell!=TRAIN_CELL:
            assert cell in f.consumed and r.flags[cell]==0
        else:
            assert d.eq_active[r.training_cell.park] and not r.training_cell.visible
        print("PASS physical assembly",side,"level",level,"confirmed once")
    print("PASS physical socket insertion, lift, flip, sweep, confirmation and recovery")


if __name__=="__main__":
    main()
