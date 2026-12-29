"""Drive the real engineer actuators against a physical L3 core fixture."""
import math
from pathlib import Path
import sys

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
import practice as p
from drills import Drill
from field_layout import FRAME,PEG,ORIGINS,TRAIN_CELL
from rmuc_field import CORE_LEVELS,SOCKET_MOUTH,Field


def main():
    model=p.build(True)
    data=mj.MjData(model)
    round_=p.Round(model,data,"stationary")
    field=round_.field
    task=Drill('assemble')
    field.started=data.time
    field.level[0]=3
    field.target[0]=True
    field.command_core(0,CORE_LEVELS[3])
    driver=round_.player
    cell=round_.training_cell
    root=driver.q
    for _ in range(340):
        round_.control(data,0,p.STOW)
        round_.advance(data,2)
    # Reproducible starting position on the central high-ground platform.
    # The following pose assignment is setup only. All subsequent movement
    # comes from the same six position actuators exposed to the operator.
    data.qpos[root:root+7]=[.970,-.355,.51638985,.31629772,-.31643359,-.63241073,.6323624]
    angles=np.array([.4371482,-.29071981,1.8261707,-.97516487,-1.35021721,1.03705273])
    data.qpos[driver.joint_q]=angles
    data.ctrl[driver.arm_acts]=angles
    driver.heading=driver._yaw(data.qpos[root+3:root+7])
    mj.mj_forward(model,data)
    def run(n,keys=0):
        for _ in range(n):
            round_.control(data,keys,angles)
            round_.advance(data,2)
            round_.update(data,keys)
    run(100)
    pin=field.pins[0]
    core=model.body("field/part52").id
    scratch=mj.MjData(model)
    lo=model.actuator_ctrlrange[driver.arm_acts,0].copy()
    hi=model.actuator_ctrlrange[driver.arm_acts,1].copy()
    lo[-1],hi[-1]=-4*math.pi,4*math.pi

    def geometry():
        vector=data.xmat[pin].reshape(3,3)@(PEG[0]-ORIGINS[70])
        return data.xpos[pin]+vector,vector/np.linalg.norm(vector)

    def command(center,axis,rotation=None):
        nonlocal angles
        scratch.qpos[:]=data.qpos
        if cell.held:
            measured_center=data.xpos[cell.body]
            measured_axis=data.xmat[cell.body].reshape(3,3)@p.NORMAL[TRAIN_CELL]
        else:
            measured=data.xmat[cell.wrist].reshape(3,3)
            measured_center=data.xpos[cell.wrist]+measured@p.TRAIN_OFFSET
            measured_axis=measured@p.TRAIN_AXIS
        actual=data.qpos[driver.joint_q].copy()
        def fk(q):
            scratch.qpos[driver.joint_q]=q
            mj.mj_kinematics(model,scratch)
            R=scratch.xmat[cell.wrist].reshape(3,3)
            pos=scratch.xpos[cell.wrist]+R@p.TRAIN_OFFSET
            return np.r_[5*pos,R@p.TRAIN_AXIS]
        # Incremental Cartesian feedback compensates gravity sag. Keep every
        # joint target within a small distance of its measured position.
        current=fk(actual)
        jac=np.column_stack([(fk(actual+np.eye(6)[i]*1e-4)-current)/1e-4 for i in range(6)])
        error=np.r_[5*(center-measured_center),axis-measured_axis]
        delta=np.linalg.solve(jac.T@jac+.018*np.eye(6),jac.T@error)
        angles=np.clip(np.clip(angles+np.clip(.35*delta,-.015,.015),actual-.07,actual+.07),lo,hi)
        run(6)
        return np.linalg.norm(error[:3])/5

    tip,n=geometry()
    for _ in range(100): command(tip+.108*n,n)
    R=data.xmat[cell.wrist].reshape(3,3)
    print("pregrasp error mm",np.linalg.norm(data.xpos[cell.wrist]+R@p.TRAIN_OFFSET-(tip+.108*n))*1000,"axis",R@p.TRAIN_AXIS@n,"joints",data.qpos[driver.joint_q]-angles,"base",data.qpos[root:root+3],flush=True)
    # Use the normal training spawn, choosing the appropriate orientation.
    assert cell.spawn(data,0.,False)
    run(20)
    assert not data.eq_active[cell.weld] and cell.held and round_.handling.pressure>10
    for _ in range(120): command(tip+.108*n,n)
    print("spawn alignment",field.insertion(data,0,TRAIN_CELL),flush=True)
    distance=.108
    for i in range(400):
        depth,radial,entry,cosine=field.insertion(data,0,TRAIN_CELL)
        if max(radial,entry)>.0045 or cosine<.995:
            distance=max(distance,-SOCKET_MOUTH-depth+.0015)
        else:
            distance=max(-.032,distance-.0009)
        command(tip+distance*n,n)
        if i%60==0:
            print("approach",i,field.insertion(data,0,TRAIN_CELL),"joint error",np.round(data.qpos[driver.joint_q]-angles,3),flush=True)
            if i>=90:
                print("arm contacts",[(model.geom(a).name or str(a),model.geom(b).name or str(b),round(float(data.contact[j].dist)*1000,2)) for j,(a,b) in enumerate(data.contact.geom) if (model.body(model.geom_bodyid[a]).name.startswith("robot/Link_") or model.body(model.geom_bodyid[b]).name.startswith("robot/Link_"))],flush=True)
        if field.mounted[0]==TRAIN_CELL: break
    for _ in range(90):
        if field.mounted[0]==TRAIN_CELL: break
        command(tip-.031*n,n)
    depth,radial,entry,cosine=field.insertion(data,0,TRAIN_CELL)
    print("actuator insertion",round(depth*1000,2),"mm radial",round(radial*1000,2),"alignment",round(cosine,4),"stage",field.stage[0],flush=True)
    if field.mounted[0]!=TRAIN_CELL:
        print("cell contacts",[(model.geom(a).name,model.geom(b).name) for a,b in data.contact.geom if a in cell.geoms or b in cell.geoms],flush=True)
    assert field.mounted[0]==TRAIN_CELL
    assert not data.eq_active[cell.weld] and cell.held
    start=data.xpos[cell.body].copy()
    up=data.xmat[core].reshape(3,3)[:,2]
    for lift in np.linspace(0,.17,110):
        command(start+lift*up,n)
        if field.stage[0]>=field.LIFTED: break
    print("actuator lift",data.qpos[field.axis_q[0]],"stage",field.stage[0],flush=True)
    assert field.stage[0]==field.LIFTED
    p_axis=data.xmat[core].reshape(3,3)@(-FRAME[:,1])
    for i in range(400):
        pivot=data.xpos[pin].copy();center=data.xpos[cell.body].copy()
        axis=data.xmat[cell.body].reshape(3,3)@p.NORMAL[TRAIN_CELL]
        measured=data.qpos[field.axis_q[0][1]]
        theta=min(.045,math.pi/2-measured+.015)
        rot=Rotation.from_rotvec(theta*p_axis).as_matrix()
        command(pivot+rot@(center-pivot)-.0015*(rot@axis),rot@axis)
        if i%30==0:
            print("P progress",round(math.degrees(measured),1),"retention force",round(field.mount_force(data,0,TRAIN_CELL),1),"joints",np.round(data.qpos[driver.joint_q],2),flush=True)
        if field.stage[0]==field.FLIPPED or field.mounted[0] is None: break
    print("actuator P",data.qpos[field.axis_q[0]],"stage",field.stage[0],flush=True)
    assert field.stage[0]==field.FLIPPED
    q_axis=data.xmat[core].reshape(3,3)@FRAME[:,0]
    for i in range(420):
        pivot=data.xpos[pin].copy();center=data.xpos[cell.body].copy()
        axis=data.xmat[cell.body].reshape(3,3)@p.NORMAL[TRAIN_CELL]
        measured=data.qpos[field.axis_q[0][2]]
        theta=np.clip(field.q_goal[0]-measured+.02,-.07,.07)
        rot=Rotation.from_rotvec(theta*q_axis).as_matrix()
        command(pivot+rot@(center-pivot)-.0015*(rot@axis),rot@axis)
        if i%60==0:
            print("Q progress",round(math.degrees(measured),1),"retention force",round(field.mount_force(data,0,TRAIN_CELL),1),flush=True)
        if field.stage[0]==field.ALIGNED and field.align_time[0] is not None and data.time-field.align_time[0]>=2.:
            break
        if field.mounted[0] is None: break
    print("actuator Q",data.qpos[field.axis_q[0]],"stage",field.stage[0],flush=True)
    assert field.stage[0]==field.ALIGNED
    assert not data.eq_active[cell.weld] and cell.held
    run(50,64)
    assert not cell.held
    run(1,64|Field.CONFIRM)
    assert field.events==[(0,3)]
    task.update(round_,data.time)
    assert task.status==2 and task.elapsed<180
    print("PASS engineer actuators insert, lift, flip, Q sweep and confirm",flush=True)


if __name__=="__main__":
    main()
