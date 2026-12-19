"""Build a collision-only training scene. Original MJCF files are never changed."""
import math
from pathlib import Path
import os
import random
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
import car_control as cc

ROOT = Path(__file__).resolve().parents[1]
ARENA = ROOT / "arena"
STOW = [0., 1.0647, 2.62, 0., 0., -1.5708]
from rmuc_field import Field, fixture_xml, align, CELL_CONTACTS
from field_layout import TRAIN_CELL,NORMAL
from vehicle_profiles import resolve_vehicle

# The pad faces close across local X; the gripper approaches along +Y.
# Center the narrower waist between the pads and put the cylinder axis along
# local +Z, leaving the socket (-axis) facing upward at the folded posture.
TRAIN_OFFSET=np.array([-.011925,.161,0.])
TRAIN_AXIS=np.array([0.,0.,1.])
TRAIN_QUAT=align(NORMAL[TRAIN_CELL],TRAIN_AXIS)
TRAIN_QUAT_FLIPPED=align(NORMAL[TRAIN_CELL],-TRAIN_AXIS)
TRAIN_GRIP=.026


class TrainingCell:
    """Reusable independent energy unit with a temporary grasp-assist weld."""
    def __init__(self,m,d):
        self.model=m
        self.body=m.body(f"field/part{TRAIN_CELL}").id
        self.wrist=m.body("robot/Link_6").id
        joint=m.joint(f"field/free{TRAIN_CELL}")
        self.q=joint.qposadr[0]
        self.v=joint.dofadr[0]
        self.park=m.equality("field/train_park").id
        self.weld=m.equality("train_grasp").id
        self.geoms=np.arange(m.body_geomadr[self.body],m.body_geomadr[self.body]+m.body_geomnum[self.body])
        self.finger_joints=[m.joint("robot/Joint_gripper_"+s) for s in ("up","down")]
        self.finger_acts=[m.actuator("robot/Joint_gripper_"+s+"_act").id for s in ("up","down")]
        self.model.geom_conaffinity[self.geoms]=CELL_CONTACTS
        self.visible=False
        self.held=False
        self.release_armed=False
        self.release_clear_until=-1.
        self.prev=False

    def spawn(self,d,grip,flip=None):
        rotation=d.xmat[self.wrist].reshape(3,3)
        position=d.xpos[self.wrist]+rotation@TRAIN_OFFSET
        quat=np.empty(4)
        flip=random.choice((False,True)) if flip is None else flip
        relative=TRAIN_QUAT_FLIPPED if flip else TRAIN_QUAT
        mj.mju_mulQuat(quat,d.xquat[self.wrist],relative)
        d.eq_active[self.park]=0
        d.eq_active[self.weld]=0
        d.qpos[self.q:self.q+3]=position
        d.qpos[self.q+3:self.q+7]=quat
        d.qvel[self.v:self.v+6]=0.
        # Place the jaws around the shaft rather than through its centre.
        for joint in self.finger_joints:
            d.qpos[joint.qposadr[0]]=TRAIN_GRIP
            d.qvel[joint.dofadr[0]]=0.
        # Avoid fighting the gripper pads while the training weld is active.
        # Field, rival and other energy-unit contacts remain enabled.
        self.model.geom_conaffinity[self.geoms]=CELL_CONTACTS&~2
        self.model.eq_data[self.weld,6:10]=relative
        d.eq_active[self.weld]=1
        self.visible=self.held=True
        self.release_clear_until=-1.
        self.release_armed=grip<.018
        mj.mj_forward(self.model,d)

    def step(self,d,keys,grip,attached=False):
        pressed=bool(keys&cc.KEY_SPAWN)
        if pressed and not self.prev and not attached:
            self.spawn(d,grip)
        self.prev=pressed
        if self.held:
            if grip<.018:
                self.release_armed=True
            if self.release_armed and grip>.030:
                d.eq_active[self.weld]=0
                self.held=False
                # The wide end flanges can snag on the simplified gripper
                # proxies as the servo opens. Give the free unit a short
                # separation interval under gravity, then restore contacts.
                self.release_clear_until=d.time+.18
            else:
                d.ctrl[self.finger_acts]=TRAIN_GRIP
        elif self.release_clear_until>=0 and d.time>=self.release_clear_until:
            self.model.geom_conaffinity[self.geoms]|=2
            self.release_clear_until=-1.

    def flags(self):
        return int(self.visible)|int(self.held)<<1


class Round:
    """Two vehicles, the actual field mechanisms and a seven-minute clock."""
    def __init__(self, model, data,opponent_mode="patrol"):
        stamp=data.time
        mj.mj_resetData(model,data)
        data.time=stamp
        self.player=Drive(model,"robot/")
        self.bot=Drive(model,"bot/")
        self.opponent_mode=opponent_mode
        for driver in (self.player,self.bot):
            driver.reset_pose(data)
        self.field=Field(model,data)
        self.training_cell=TrainingCell(model,data)
        self.flags={}
        mj.mj_forward(model,data)

    def control(self,data,keys,joints,connected=True,grip=None):
        self.field.step(data, keys if connected else keys & 64)
        if self.training_cell.visible and not self.training_cell.held and data.eq_active[self.training_cell.park]:
            self.training_cell.visible=False
        if self.opponent_mode=="patrol":
            self.bot.auto(data)
        else:
            self.bot.drive(data,0.,0.,0.)
        self.player.apply(data,keys if self.field.left else keys & 64,joints,grip)
        self.training_cell.step(data,keys if connected else 0,self.player.grip_target,self.field.is_attached(TRAIN_CELL))

    def update(self,data,keys):
        f=self.field
        self.flags[43]=1 | (f.left<<1) | (int(f.started is not None)<<10)
        self.flags[44]=f.status() | (int(self.player.grip_target>.017)<<10)
        self.flags[15]=1 | (round(100*f.extension[f.side])<<1) | (f.phase[f.side]<<8)
        self.flags[TRAIN_CELL]=self.training_cell.flags()
        for k in range(58,70):
            self.flags[k]=int(k not in f.consumed)
        for side in range(2):
            self.flags[70+side]=1|(f.stage[side]<<1)|(min(2047,f.completed[side])<<5)
            self.flags[72+side]=1|(min(16383,round(1000*max(0.,f.depth[side])))<<1)|(int(data.time<f.confirm_block_until[side])<<15)
        for i,q in enumerate(self.player.joint_q):
            deg=math.degrees(data.qpos[q])
            if i==5:
                deg=math.remainder(deg,360.)
            self.flags[4+2*i]=1 | (max(0,min(32767,round((deg+240)*50)))<<1)


def practice_arena():
    cache = ROOT / "verify/results/practice_v2.xml"
    sources = [Path(__file__), *ARENA.glob("*.xml")]
    source_stamp=max(p.stat().st_mtime_ns for p in sources)
    if cache.exists() and cache.stat().st_mtime_ns > source_stamp:
        return cache
    original = mj.MjModel.from_xml_path(str(ARENA / "model.xml"))
    data = mj.MjData(original)
    mj.mj_forward(original, data)
    # Retain long road patches and low terrain. Omit small decorative convex hulls.
    R = data.geom_xmat.reshape(-1, 3, 3)
    a = original.geom_aabb
    center = data.geom_xpos + (R @ a[:, :3, None])[:, :, 0]
    extent = (abs(R) @ a[:, 3:, None])[:, :, 0]
    span = np.max(extent, axis=1)
    low = center[:, 2] - extent[:, 2]
    keep = ((span >= .245) | ((low < .35) & (span >= .15)) |
            (original.geom_type == mj.mjtGeom.mjGEOM_HFIELD))
    # Remove static collision proxies for the moving portions of CAD equipment.
    x,y,z=center.T
    u,v=(x-y)*.70710678,(x+y)*.70710678
    live=((abs(u)<.55)&(abs(v)<.94)&(z>.68)) | (
          (abs(abs(x)-3.10)<.35)&(abs(abs(y)-3.89)<.35)&(z>1.32)&(z<1.64)) | (
          (abs(abs(x)-11.624)<.54)&(abs(y)<.54)&(z>.58)&(z<1.06)) | (
          (abs(abs(x)-13.201)<.12)&(abs(abs(y)-6.553)<.28)&(abs(z-.528)<.28))
    keep &= ~live
    names = {original.geom(i).name for i in np.flatnonzero(keep & (original.geom_contype != 0))}
    scene = ET.parse(ARENA / "model.xml").getroot()
    for include in list(scene.iter("include")):
        parent = scene if include in list(scene) else scene.find("worldbody")
        parent.remove(include)
        filename = include.get("file")
        if not filename.startswith("visual"):
            parent.extend(ET.parse(ARENA / filename).getroot())
    world = scene.find("worldbody")
    used = set()
    for body in [world, *world.iter("body")]:
        geoms = body.findall("geom")
        if not geoms:
            continue
        kept = [g for g in geoms if g.get("name") in names or
                (g.get("name", "").endswith("__collision"))]
        used.update(g.get("mesh") for g in kept)
        body[:] = [g for g in body if g.tag != "geom"] + kept
    for asset in scene.findall("asset"):
        asset[:] = [m for m in asset if m.tag != "mesh" or m.get("name") in used]
        for entry in asset:
            if entry.get("file"):
                entry.set("file", (ARENA / entry.get("file")).as_posix())
    scene.find("option").set("timestep", "0.001")
    cache.parent.mkdir(exist_ok=True, parents=True)
    temp = cache.with_suffix(f".{os.getpid()}.tmp")
    ET.ElementTree(scene).write(temp, encoding="utf-8")
    try:
        temp.replace(cache)
    except PermissionError:
        # Another publisher may have just built and opened the same cache.
        if not cache.exists() or cache.stat().st_mtime_ns<=source_stamp:
            raise
        temp.unlink()
    return cache


def proxy_robot(index,vehicle=None):
    """Link bounds for external contacts only, preserve inertias and joint frames."""
    _,path=resolve_vehicle(vehicle,"opponent" if index else "player")
    xml = ET.parse(path).getroot()
    xml.find("compiler").attrib.pop("meshdir", None)
    for asset in xml.findall("asset"):
        xml.remove(asset)
    for body in xml.iter("body"):
        boxes = []
        for g in body.findall("geom"):
            if g.get("name", "").endswith("_tire"):
                g.attrib.pop("material", None)
                continue
            if g.get("class") == "collision":
                p = np.fromstring(g.get("pos", "0 0 0"), sep=" ")
                s = np.fromstring(g.get("size"), sep=" ")
                boxes.extend([p-s, p+s])
            body.remove(g)
        if body.get("name") in ("Link_gripper_up", "Link_gripper_down"):
            # Opposed soft pads. In Link_6 they close around (-12,161,2) mm.
            up = body.get("name").endswith("_up")
            ET.SubElement(body, "geom", name="pad_" + ("up" if up else "down"),
                          type="box", pos="-.002 .0109 -.059" if up else ".0705 .002 -.0141",
                          size=".007 .018 .018" if up else ".018 .007 .018",
                          friction="1.45 .008 .0003", condim="4", priority="6",
                          solref=".009 1", group="3")
        elif boxes:
            lo, hi = np.min(boxes, axis=0), np.max(boxes, axis=0)
            ET.SubElement(body, "geom", type="box", pos=" ".join(map(str, (hi+lo)/2)),
                          size=" ".join(map(str, (hi-lo)/2)), group="3")
    for g in xml.find("worldbody").iter("geom"):
        g.set("contype", str(2 << index))
        g.set("conaffinity", str(1 | 8 | (4 >> index)))
    return mj.MjSpec.from_string(ET.tostring(xml, encoding="unicode"))


def build(two=False, start=(2., -6., -.14),player_vehicle=None,opponent_vehicle=None):
    spec = mj.MjSpec.from_file(str(practice_arena()))
    spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
    spec.memory = 64 * 1024 * 1024
    for i in range(1 + int(two)):
        child = proxy_robot(i,opponent_vehicle if i else player_vehicle)
        child.memory = spec.memory
        frame = spec.worldbody.add_frame()
        frame.pos = [6.8, -2.45, -.045] if i else start
        spec.attach(child, prefix="bot/" if i else "robot/", frame=frame)
    if two:
        target = mj.MjSpec.from_string(fixture_xml())
        target.option.timestep = .001
        target.option.cone = spec.option.cone
        target.option.integrator = spec.option.integrator
        target.memory = spec.memory
        spec.attach(target, prefix="field/", frame=spec.worldbody.add_frame())
        spec.add_equality(name="train_grasp",type=mj.mjtEq.mjEQ_WELD,
                          name1="robot/Link_6",name2=f"field/part{TRAIN_CELL}",
                          objtype=mj.mjtObj.mjOBJ_BODY,active=0,
                          data=[0.,0.,0.,*TRAIN_OFFSET,*TRAIN_QUAT,1.],
                          solref=[.012,1.])
    model = spec.compile()
    # Two physics steps per control cycle. Full-resolution MJCF keeps its own settings.
    model.opt.timestep = .004
    for i in range(1 + int(two)):
        prefix = "bot/" if i else "robot/"
        for w in ("A0", "B1", "B2", "A3"):
            tire = model.geom(prefix + "wheel_" + w + "_tire")
            # Equivalent omni drive supplies the tangential force at wheel contacts.
            tire.priority[0] = 5
            tire.friction[:] = [.015, .001, .0001]
            tire.solref[:] = [.016, 1.]
    return model


def visual_ids(model):
    """Keep UE tags stable even when MuJoCo fuses empty joint-axis bodies."""
    links = {1:"base_link", 2:"Link_store_left", 15:"Link_gripper_up",
             16:"Link_gripper_down", 17:"Link_store_right",
             18:"wheel_A0", 19:"wheel_B1", 20:"wheel_B2", 21:"wheel_A3"}
    links.update({2*i+2:f"Link_{i}" for i in range(1,7)})
    ids = {model.body(prefix+name).id: offset+i for prefix,offset in
           [("robot/",0),("bot/",21)] for i,name in links.items()}
    ids.update({model.body(f"field/part{k}").id:k for k in range(43,75)})
    return ids

class Drive(cc.CarController):
    """Equivalent planar drive, bounded by the last solved normal load per wheel."""
    def __init__(self, model, prefix):
        super().__init__(model, prefix)
        self.base = model.body(prefix+"base_link").id
        self.q = model.joint(prefix+"root").qposadr[0]
        self.v = model.joint(prefix+"root").dofadr[0]
        self.joint_q = model.jnt_qposadr[model.actuator_trnid[self.arm_acts,0]]
        self.wheels = [model.body(prefix+"wheel_"+name).id for name in ("A0","B1","B2","A3")]
        self.grip = [model.actuator(prefix+"Joint_gripper_"+s+"_act").id for s in ("up","down")]
        self.loads = np.zeros(4)
        self.wrench = np.zeros(6)
        self.wheel_index = {model.geom(prefix+"wheel_"+s+"_tire").id: i
                            for i,s in enumerate(("A0","B1","B2","A3"))}
        self.mass = model.body_subtreemass[self.base]
        self.heading = 0.
        self.patrol = 1
        self.grip_target = 0.

    def reset_pose(self, data):
        for a, angle in zip(self.arm_acts, STOW):
            data.qpos[self.model.jnt_qposadr[self.model.actuator_trnid[a,0]]] = angle
            data.ctrl[a] = angle

    def apply(self, data, keys, joints, grip=None):
        self.keys, self.joints = keys, joints
        f = int(bool(keys & cc.KEY_W)) - int(bool(keys & cc.KEY_S))
        l = int(bool(keys & cc.KEY_A)) - int(bool(keys & cc.KEY_D))
        r = int(bool(keys & cc.KEY_Q)) - int(bool(keys & cc.KEY_E))
        scale = max(1., math.hypot(f, l))
        boost=1.65 if keys & cc.KEY_SPRINT else 1.
        self.drive(data, f*.95*boost/scale, l*.80*boost/scale, r*1.8)
        for a, angle in zip(self.arm_acts, joints):
            if self.model.actuator_ctrllimited[a]:
                lo, hi = self.model.actuator_ctrlrange[a]
                angle=min(hi, max(lo, angle))
            data.ctrl[a] = angle
        self.grip_target = (.035 if keys & 64 else 0.) if grip is None else float(np.clip(grip,0.,.035))
        # A keyboard toggle gives a stable endpoint. Rate-limit the actuator
        # request to avoid a discontinuous force application at the pads.
        increment=.12*2*self.model.opt.timestep
        data.ctrl[self.grip] += np.clip(self.grip_target-data.ctrl[self.grip],-increment,increment)

    def auto(self, data):
        x,y = data.qpos[self.q:self.q+2]
        if x >= 8.08:
            self.patrol = -1
        if x <= 6.73:
            self.patrol = 1
        self.heading = 0.
        self.drive(data, .53*self.patrol, max(-.6,min(.6, 3*(-2.45-y))), 0.)

    def drive(self, d, vx, vy, wz):
        self.loads.fill(0)
        for k, (a,b) in enumerate(d.contact.geom):
            j = self.wheel_index.get(a, self.wheel_index.get(b))
            if j is not None and abs(d.contact.frame[k,2]) > .55:
                mj.mj_contactForce(self.model, d, k, self.wrench)
                self.loads[j] += max(0.,self.wrench[0])
        yaw = self._yaw(d.qpos[self.q+3:self.q+7])
        c,s = math.cos(yaw), math.sin(yaw)
        wx, wy = d.qvel[self.v:self.v+2]
        # Local angular velocity projected on world up, including model's -90deg roll.
        self.yaw_rate = d.xmat[self.base,6:9] @ d.qvel[self.v+3:self.v+6]
        if wz or self.loads.sum() < 1:
            self.heading = yaw
        err = math.remainder(self.heading-yaw, math.tau)
        turn = max(-9.,min(9., 12*(wz-self.yaw_rate)+24*err))
        # Plane normal of the chassis (model up is local -Y) compensates slope.
        ax = 19*(c*vx-s*vy-wx) + 9.81*d.xmat[self.base,1]
        ay = 19*(s*vx+c*vy-wy) + 9.81*d.xmat[self.base,4]
        for j, (body, act, sign, side) in enumerate(zip(
                self.wheels, self.wheel_acts, (-1,1,1,-1), (1,-1,1,-1))):
            d.ctrl[act] = max(-25.,min(25.,(vx+sign*vy-side*.417*wz)/.06))
            x,y = d.xpos[body,:2] - d.xpos[self.base,:2]
            fx = self.mass*.25*ax - y*turn/.348
            fy = self.mass*.25*ay + x*turn/.348
            gain = min(1., .8*self.loads[j]/max(1e-8,math.hypot(fx,fy)))
            d.xfrc_applied[body,0] = fx*gain
            d.xfrc_applied[body,1] = fy*gain

