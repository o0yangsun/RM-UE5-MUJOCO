"""Compare the running MuJoCo arm with the supplied V27 HTML kinematics."""
from pathlib import Path
import argparse
import json
import re
import random
import sys
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"bridge"))
from practice import Round,STOW,build,TRAIN_OFFSET,TRAIN_GRIP,TRAIN_AXIS
from field_layout import NORMAL,TRAIN_CELL
from rmuc_field import CELL_CONTACTS
import car_control as cc


def numbers(value):
    return np.array([float(x.strip()) for x in value.split(",")])


def reference(html):
    text=html.read_text(encoding="utf-8")
    urdf=ET.fromstring(json.loads(re.search(r'window\.URDF_TEXT\s*=\s*("(?:\\.|[^"\\])*")',text).group(1)))
    rows=[]
    for i in range(1,7):
        name=f"Joint_{i}"
        origin=urdf.find(f'joint[@name="{name}"]/origin')
        pos=np.fromstring(origin.get("xyz"),sep=" ")
        rotation=Rotation.from_euler("xyz",np.fromstring(origin.get("rpy"),sep=" "))
        if i==1:
            offset=np.array([.08,.06,.06])
            pivot=numbers(re.search(r'const J1_PIVOT\s*=\s*\[([^\]]+)\]',text).group(1))+offset
            axis=np.array([0.,-1.,0.])
            pos+=offset
            rotation=Rotation.from_euler("z",60,degrees=True)*rotation
        else:
            found=re.search(rf'{name}:\s*\{{\s*pivot:\s*\[([^\]]+)\],\s*axis:\s*\[([^\]]+)\]',text)
            pivot,axis=map(numbers,found.groups())
            axis/=np.linalg.norm(axis)
            if i==3:
                ref=np.array([0.,1.,0.]) if abs(axis[1])<.9 else np.array([1.,0.,0.])
                e1=np.cross(axis,ref)
                e1/=np.linalg.norm(e1)
                e2=np.cross(axis,e1)
                pivot+=-.015*e1-.040*e2
        rows.append((pos,rotation,pivot,axis))
    return rows


def check(html=None):
    model=build(True,(3.8,-4.3,-.09))
    data=mj.MjData(model)
    state=Round(model,data)
    if html:
        refs=reference(html)
    else:
        rows=json.loads((ROOT/"config/arm_v27_reference.json").read_text(encoding="utf-8"))
        refs=[(np.array(r["position_m"]),Rotation.from_quat(r["rotation_quat_xyzw"]),
               np.array(r["pivot_m"]),np.array(r["axis"])) for r in rows]
    max_position=max_axis=max_angle=0.
    for angles in (STOW,[.65,.30,1.4,.9,.25,-.8],[-.7,-.65,.8,-1.2,-.3,.6]):
        data.qpos[state.player.joint_q]=angles
        mj.mj_forward(model,data)
        body=model.body("robot/base_link").id
        pos=data.xpos[body].copy()
        rot=Rotation.from_matrix(data.xmat[body].reshape(3,3))
        for i,(angle,(offset,initial,pivot,axis)) in enumerate(zip(angles,refs),1):
            joint=model.joint(f"robot/Joint_{i}").id
            max_position=max(max_position,np.linalg.norm(data.xanchor[joint]-(pos+rot.apply(pivot))))
            max_axis=max(max_axis,np.linalg.norm(data.xaxis[joint]-rot.apply(axis)))
            turn=Rotation.from_rotvec(axis*angle)
            pos=pos+rot.apply(pivot+turn.apply(offset-pivot))
            rot=rot*turn*initial
            body=model.body(f"robot/Link_{i}").id
            max_position=max(max_position,np.linalg.norm(pos-data.xpos[body]))
            max_angle=max(max_angle,(rot.inv()*Rotation.from_matrix(data.xmat[body].reshape(3,3))).magnitude())
    print("HTML FK maximum position error mm",max_position*1000,
          "axis error",max_axis,"angle error deg",np.degrees(max_angle))
    assert max_position<.0001 and max_axis<.0001 and max_angle<.0002
    limits=np.array([[-2.4,2.4],[np.pi/3-2.1,np.pi/3+.05],
                     [5*np.pi/6-2.65,5*np.pi/6+.05],[-3.14,3.14],[-np.pi/2,np.pi/2]])
    if html:
        source=html.read_text(encoding="utf-8")
        firmware=json.loads(re.search(r'const FIRMWARE_LIMITS\s*=\s*(\[.*?\]);',source,re.S).group(1))
        sign=json.loads(re.search(r'const CAD_SIGN\s*=\s*(\[[^\]]+\])',source).group(1))
        fold=[0,np.pi/3,5*np.pi/6,0,0,-np.pi/2]
        limits=np.sort(np.asarray(fold)[:,None]+np.asarray(sign)[:,None]*firmware,axis=1)[:5]
        limits[4]=[-np.pi/2,np.pi/2]
    for i,act in enumerate(state.player.arm_acts):
        joint=model.actuator_trnid[act,0]
        assert bool(model.jnt_limited[joint])==(i<5)
        assert bool(model.actuator_ctrllimited[act])==(i<5)
        if i<5:
            assert np.allclose(model.jnt_range[joint],limits[i])
            assert np.allclose(model.actuator_ctrlrange[act],limits[i])
    print("PASS HTML joint limits with J5 ±90 degrees, continuous J6")

    state=Round(model,data)
    def step(key,n,angles=STOW,grip=None):
        for _ in range(n):
            state.control(data,key,angles,grip=grip)
            state.advance(data,2)
            state.update(data,key)
    step(0,125)
    step(cc.KEY_SPAWN,1)
    cell=state.training_cell
    # The folded J5 sweep passes through the storage rack. Only the
    # explicit assistance mode bypasses chassis contact on this path.
    folded=STOW.copy()
    for flip in (False,True):
        cell.spawn(data,0.,flip,assist=True)
        for target in (np.pi/2,-np.pi/2,0.):
            folded[4]=target
            peak=0.
            for _ in range(400):
                step(0,1,folded)
                local=data.xmat[cell.wrist].reshape(3,3).T@(data.xpos[cell.body]-data.xpos[cell.wrist])
                error=np.linalg.norm(local-TRAIN_OFFSET)
                peak=max(peak,error)
            assert peak<.01 and error<.006,(target,peak,error)
            assert abs(data.qpos[state.player.joint_q[4]]-target)<.08
            print("folded J5",round(np.degrees(target)),"deg peak error mm",round(peak*1000,2))
    angles=[.65,.15,1.3,.5,0.,-1.5708]
    step(0,250,angles)
    local=data.xmat[cell.wrist].reshape(3,3).T@(data.xpos[cell.body]-data.xpos[cell.wrist])
    print("training cell grasp offset error mm",np.linalg.norm(local-TRAIN_OFFSET)*1000)
    assert np.linalg.norm(local-TRAIN_OFFSET)<.004 and cell.held and state.field.count==[6,6]
    assert all(abs(data.qpos[j.qposadr[0]]-TRAIN_GRIP)<.004 for j in cell.finger_joints)
    axis=data.xmat[cell.body].reshape(3,3)@NORMAL[TRAIN_CELL]
    wrist_rotation=data.xmat[cell.wrist].reshape(3,3)
    assert abs(axis@(wrist_rotation@TRAIN_AXIS))>.999
    assert abs(axis@(wrist_rotation@np.array([0.,1.,0.])))<.02
    offsets=np.array([data.geom("robot/pad_"+s).xpos-data.xpos[cell.body] for s in ("up","down")])
    axial=offsets@axis
    radial=np.linalg.norm(offsets-axial[:,None]*axis,axis=1)
    # The two pads must contact the middle waist, away from either flange.
    assert np.max(np.abs(axial))<.014
    inner=radial-model.geom("robot/pad_up").size[0]
    assert np.all((inner>.029)&(inner<.036))
    print("waist grip axial offsets mm",np.round(axial*1000,2),
          "pad inner radii mm",np.round(inner*1000,2))
    # Sweep the held cell through both ends of the newly expanded wrist range.
    for flip in (False,True):
        assert cell.spawn(data,0.,flip)
        for target in (np.pi/2,-np.pi/2,0.):
            angles[4]=target
            step(0,370,angles)
            local=data.xmat[cell.wrist].reshape(3,3).T@(data.xpos[cell.body]-data.xpos[cell.wrist])
            err=np.linalg.norm(local-TRAIN_OFFSET)
            velocity=np.linalg.norm(data.qvel[cell.v:cell.v+6])
            assert abs(data.qpos[state.player.joint_q[4]]-target)<.08
            assert cell.held and not data.eq_active[cell.weld]
            assert err<.006 and velocity<.35,(target,err,velocity)
            print("J5 hold",round(np.degrees(target)),"deg error mm",round(err*1000,2),"velocity",round(velocity,3))
    height=data.xpos[cell.body,2]
    step(64,90,angles)
    assert not cell.held and not data.eq_active[cell.weld]
    assert data.xpos[cell.body,2]<height-.08
    assert all(model.geom_conaffinity[cell.geoms]==CELL_CONTACTS)
    step(0,2,angles)
    step(cc.KEY_SPAWN,1,angles)
    assert cell.held and state.field.count==[6,6]
    # An already-open hardware controller can still request a unit.
    step(0,5,angles,grip=.035)
    step(cc.KEY_SPAWN|cc.KEY_SPRINT,1,angles,grip=.035)
    step(0,10,angles,grip=.035)
    assert cell.held and not cell.release_armed
    step(0,10,angles,grip=.015)
    assert cell.release_armed
    step(0,10,angles,grip=.035)
    assert not cell.held
    random.seed(7)
    orientations=set()
    for _ in range(12):
        cell.spawn(data,0.)
        axis=data.xmat[cell.body].reshape(3,3)@NORMAL[TRAIN_CELL]
        orientations.add(round(axis@(data.xmat[cell.wrist].reshape(3,3)@TRAIN_AXIS)))
    assert orientations=={-1,1}
    state=Round(model,data)
    assert not state.training_cell.visible and data.eq_active[state.training_cell.park]
    for i in range(950):
        angles=STOW.copy()
        angles[5]+=min(4*np.pi,i*.016)
        step(0,1,angles)
    assert abs(data.qpos[state.player.joint_q[-1]]-angles[5])<.08
    print("J6 physical travel deg",np.degrees(data.qpos[state.player.joint_q[-1]]-STOW[-1]))
    print("PASS HTML alignment and independent spawn, wrist following, release, respawn, reset")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("html",type=Path,nargs="?",help="Optional original V27 HTML; otherwise use the exported reference")
    args=parser.parse_args()
    check(args.html)
