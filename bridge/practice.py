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
from heavy_weapon import ProjectilePool,projectile_xml,BALL_COUNT,BALL_WIRE_START
from cell_handling import Handling
from chassis import WheelDrive
from opponent import Sparring
from combat import Referee,add_robot_armor

HEAVY_WHEELS=[f"Link_wheel{i}" for i in range(1,5)]
HEAVY_HOME=[-math.atan2(.92067,.39034),0.]
HEAVY_LINKS={1:"base_link",4:"Link_yaw",6:"Link_pitch",**{18+i:w for i,w in enumerate(HEAVY_WHEELS)}}

# The pad faces close across local X; the gripper approaches along +Y.
# Center the narrower waist between the pads and put the cylinder axis along
# local +Z, leaving the socket (-axis) facing upward at the folded posture.
TRAIN_OFFSET=np.array([-.011925,.161,0.])
TRAIN_AXIS=np.array([0.,0.,1.])
TRAIN_QUAT=align(NORMAL[TRAIN_CELL],TRAIN_AXIS)
TRAIN_QUAT_FLIPPED=align(NORMAL[TRAIN_CELL],-TRAIN_AXIS)
TRAIN_GRIP=.024


class TrainingCell:
    """P places a free unit between the pads. Shift+P opts into assistance."""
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
        self.model.actuator_forcerange[self.finger_acts,0]=-40.
        self.visible=False
        self.held=False
        self.release_armed=False
        self.assisted=False
        self.prev=False

    def spawn(self,d,grip,flip=None,assist=False):
        rotation=d.xmat[self.wrist].reshape(3,3)
        position=d.xpos[self.wrist]+rotation@TRAIN_OFFSET
        quat=np.empty(4)
        flip=random.choice((False,True)) if flip is None else flip
        relative=TRAIN_QUAT_FLIPPED if flip else TRAIN_QUAT
        mj.mju_mulQuat(quat,d.xquat[self.wrist],relative)
        # A spawn must not inject a cell into a wall, the tray or another
        # unit. Check the actual shell at the requested pose before committing.
        saved=d.qpos[self.q:self.q+7].copy()
        old_mask=self.model.geom_conaffinity[self.geoms].copy()
        self.model.geom_conaffinity[self.geoms]=CELL_CONTACTS & ~2 if assist else CELL_CONTACTS
        d.qpos[self.q:self.q+7]=np.r_[position,quat]
        mj.mj_fwdPosition(self.model,d)
        for i,(a,b) in enumerate(d.contact.geom):
            if d.contact.dist[i]>=-.002:
                continue
            if self.model.geom_bodyid[a]==self.body:
                other=b
            elif self.model.geom_bodyid[b]==self.body:
                other=a
            else:
                continue
            if self.model.geom(other).name in ("robot/pad_up","robot/pad_down"):
                continue
            d.qpos[self.q:self.q+7]=saved
            self.model.geom_conaffinity[self.geoms]=old_mask
            mj.mj_forward(self.model,d)
            return False
        d.eq_active[self.park]=0
        d.eq_active[self.weld]=0
        wrist_velocity=np.zeros(6)
        mj.mj_objectVelocity(self.model,d,mj.mjtObj.mjOBJ_BODY,self.wrist,wrist_velocity,0)
        d.qvel[self.v:self.v+3]=wrist_velocity[3:]+np.cross(wrist_velocity[:3],rotation@TRAIN_OFFSET)
        cell_rotation=np.empty(9)
        mj.mju_quat2Mat(cell_rotation,quat)
        d.qvel[self.v+3:self.v+6]=cell_rotation.reshape(3,3).T@wrist_velocity[:3]
        # Place the jaws around the shaft rather than through its centre.
        for joint in self.finger_joints:
            d.qpos[joint.qposadr[0]]=TRAIN_GRIP
            d.qvel[joint.dofadr[0]]=0.
        self.assisted=assist
        self.model.eq_data[self.weld,6:10]=relative
        d.eq_active[self.weld]=assist
        d.ctrl[self.finger_acts]=TRAIN_GRIP if assist else 0.
        self.visible=self.held=True
        self.release_armed=grip<.018
        mj.mj_forward(self.model,d)
        return True

    def release_assist(self,d):
        d.eq_active[self.weld]=0
        self.assisted=False
        self.held=False
        self.model.geom_conaffinity[self.geoms]|=2

    def step(self,d,keys,grip,blocked=False):
        pressed=bool(keys&cc.KEY_SPAWN)
        if pressed and not self.prev and not blocked:
            self.spawn(d,grip,assist=bool(keys&cc.KEY_SPRINT))
        self.prev=pressed
        if self.held:
            if grip<.018:
                self.release_armed=True
            if not self.release_armed:
                d.ctrl[self.finger_acts]=TRAIN_GRIP if self.assisted else 0.
            elif self.assisted:
                if grip>.030:
                    # Unload the training support after the fingers spread.
                    if min(d.qpos[j.qposadr[0]] for j in self.finger_joints)>.031:
                        self.release_assist(d)
                else:
                    d.ctrl[self.finger_acts]=TRAIN_GRIP


class Round:
    """Two vehicles, the actual field mechanisms and a seven-minute clock."""
    def __init__(self, model, data,opponent_mode="patrol",competition=False):
        stamp=data.time
        mj.mj_resetData(model,data)
        data.time=stamp
        self.player=make_driver(model,"robot/")
        self.bot=make_driver(model,"bot/")
        self.opponent_mode=opponent_mode
        self.sparring=Sparring() if opponent_mode=="sparring" else None
        for driver in (self.player,self.bot):
            driver.reset_pose(data)
        self.field=Field(model,data,competition)
        self.referee=Referee(model,self.field,(self.player,self.bot))
        self.training_cell=None if self.player.heavy else TrainingCell(model,data)
        self.handling=Handling(model,self.field,self.training_cell) if self.training_cell else None
        self.projectiles=ProjectilePool(model,data,self.referee,0) if self.player.heavy else None
        self.opponent_projectiles=ProjectilePool(model,data,self.referee,1) if self.bot.heavy else None
        self.pools=[p for p in (self.projectiles,self.opponent_projectiles) if p is not None]
        self.flags={}
        self.last_keys=0
        self.last_assembly_presence=data.time
        mj.mj_forward(model,data)

    def control(self,data,keys,joints,connected=True,grip=None):
        if connected and keys&(1<<19) and not self.last_keys&(1<<19):
            self.referee.buy_revive(0,data.time)
        pressed=keys&~self.last_keys if connected else 0
        self.last_keys=keys
        if self.referee.result<0:
            field_keys=keys if connected else keys&64
            if self.field.competition and not self.referee.alive(0):
                field_keys&=64|Field.TEAM
            if self.field.competition:
                owner=self.field.sync_owner if self.field.sync_owner is not None else 1
                near=np.linalg.norm(data.xpos[self.player.base,:2]-data.xpos[self.field.pins[owner],:2])<1.45
                if near:
                    self.last_assembly_presence=data.time
                elif not self.field.target[owner]:
                    field_keys&=~Field.CORE
                elif data.time-self.last_assembly_presence>=15. and self.field.stage[owner]!=self.field.RECOVERING:
                    self.field.abort_at[owner]=data.time
            if self.handling and self.handling.grasp is not None and self.handling.grasp in self.field.mounted:
                field_keys &= ~64  # opening command alone does not release the cell
            self.field.step(data,field_keys)
        if self.training_cell and self.training_cell.visible and not self.training_cell.held and data.eq_active[self.training_cell.park]:
            self.training_cell.visible=False
        self.referee.update(data)
        if pressed&(1<<22):
            self.referee.order(0,data.time)
        if pressed&(1<<23):
            self.referee.order(0,data.time,heal=True)
        if (self.opponent_mode!="stationary" and self.bot.heavy and self.referee.ammo[1]==0
                and self.field.competition and self.referee.ammo_due[1] is None):
            self.referee.order(1,data.time)
        for team,driver in enumerate((self.player,self.bot)):
            driver.chassis.enabled=(self.referee.alive(team) or
                self.referee.result<0 and data.time<self.referee.disengage_until[team])
            power=driver.chassis.power
            power.advance(data.time)
            power.limit=min(200.,power.LIMIT_W*2) if data.time<self.referee.boost_until[team] else power.LIMIT_W
        self.player.chassis.righting(data,connected and not self.field.competition
                                     and bool(keys & cc.KEY_RESCUE) and not any(k is not None for k in self.field.mounted))
        if self.sparring:
            self.sparring.move(self,data)
        elif self.opponent_mode=="patrol" and self.referee.alive(1):
            self.bot.auto(data)
        else:
            self.bot.drive(data,0.,0.,0.)
        alive=self.referee.alive(0) and self.field.left>0
        allowed=alive or self.referee.result<0 and data.time<self.referee.disengage_until[0]
        drive_keys=keys if allowed else 0
        self.player.apply(data,drive_keys,joints if allowed else self.player.held_targets(data),grip)
        if self.training_cell:
            cell=self.training_cell
            self.handling.gentle=bool(drive_keys & cc.KEY_GENTLE)
            cell.model.actuator_forcerange[cell.finger_acts,0]=-5. if self.handling.gentle else -40.
            if not allowed:
                cell.release_armed=True
                if cell.assisted:
                    cell.release_assist(data)
                data.ctrl[self.player.grip]=.040
            blocked=(self.field.is_attached(TRAIN_CELL) or TRAIN_CELL in self.handling.slots
                     or self.handling.grasp not in (None,TRAIN_CELL))
            cell.step(data,keys if connected and alive else 0,self.player.grip_target,blocked)
        if self.projectiles:
            self.projectiles.step(data,keys if connected and alive else 0)
        if self.opponent_projectiles:
            fire=0
            if self.opponent_mode!="stationary" and self.field.started is not None and self.referee.alive(1) and self.referee.alive(0):
                origin=data.site_xpos[self.opponent_projectiles.site]
                target=self.referee.aim_target(data,0,origin)
                ready=self.bot.aim_at(data,origin,target)
                interval=.65 if self.sparring else 1.
                if (ready and data.time-self.opponent_projectiles.last_fire>=interval
                        and (not self.sparring or self.sparring.may_fire(self.referee))):
                    fire=1<<18
            self.opponent_projectiles.step(data,fire)

    def advance(self,data,nsub):
        """Use shorter substeps for the held cell and flying projectiles."""
        model=self.player.model
        flying=any(pool.active for pool in self.pools)
        holding=self.handling is not None and (self.training_cell.held or self.handling.active)
        assembling=any(k is not None for k in self.field.mounted) or any(
            self.field.target[side] and self.field.radial_error[side]>=0 for side in range(2))
        original_step=model.opt.timestep
        original_ratio=model.opt.impratio
        if holding:
            model.opt.impratio=10.  # reduce creep in the elliptic friction cone
        # Keep the control/publish interval unchanged while avoiding numerical
        # oscillations at the small, stiff pad contacts.
        odd_short_interval=original_step==.002 and nsub%2!=0
        model.opt.timestep=.002 if flying or holding or assembling or odd_short_interval else .004
        steps=round(nsub*original_step/model.opt.timestep)
        try:
            if not flying:
                mj.mj_step(model,data,nstep=steps)
            else:
                for _ in range(steps):
                    for pool in self.pools:
                        pool.before_step(data)
                    mj.mj_step(model,data)
                    for pool in self.pools:
                        pool.inspect_contacts(data)
        finally:
            model.opt.timestep=original_step
            model.opt.impratio=original_ratio
        mj.mj_kinematics(model,data)
        if self.handling:
            self.handling.measure(data)

    def update(self,data,keys):
        f=self.field
        self.flags[43]=1 | (f.left<<1) | (int(f.started is not None)<<10)
        self.flags[44]=f.status() | (int(self.player.grip_target>.017)<<10)
        self.flags[15]=1 | (round(100*f.extension[f.side])<<1) | (f.phase[f.side]<<8)
        self.flags[TRAIN_CELL]=self.handling.flags() if self.handling else 0
        if self.projectiles:
            self.flags.update(self.projectiles.flags())
            self.flags[1]=1|(min(32767,self.projectiles.shots)<<1)
            self.flags[22]=1|(min(32767,self.projectiles.hits)<<1)
        if self.opponent_projectiles:
            self.flags.update(self.opponent_projectiles.flags())
        for k in range(58,70):
            self.flags[k]=int(k not in f.consumed)
        for side in range(2):
            self.flags[70+side]=1|(f.stage[side]<<1)|(min(2047,f.completed[side])<<5)
            self.flags[72+side]=1|(min(16383,round(1000*max(0.,f.depth[side])))<<1)|(int(data.time<f.confirm_block_until[side])<<15)
        for i,q in enumerate(self.player.joint_q):
            deg=math.degrees(data.qpos[q])
            if self.player.heavy and i==0:
                deg=math.remainder(deg-math.degrees(HEAVY_HOME[0]),360.)
            elif i==5:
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
    profile,path=resolve_vehicle(vehicle,"opponent" if index else "player")
    xml = ET.parse(path).getroot()
    if profile["layout"]=="heavy_42mm":
        # Leave space for the four actual inclined armor faces. A larger
        # chassis proxy would intercept a shot before the CAD strike surface.
        xml.find('.//geom[@name="chassis"]').set("size",".24 .17 .114")
        for geom in xml.find("worldbody").iter("geom"):
            geom.set("contype",str(2<<index))
            geom.set("conaffinity",str(1|8|(4>>index)))
        add_robot_armor(xml,True)
        return mj.MjSpec.from_string(ET.tostring(xml,encoding="unicode"))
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
                          type="box", pos="-.005 .0109 -.059" if up else ".0705 .005 -.0141",
                          size=".0058 .018 .018" if up else ".018 .0058 .018",
                          friction="1.25 .013 .002", condim="6", priority="6",
                          solref=".006 1", solimp=".97 .995 .001", group="3")
        elif body.get("name","").startswith("Link_store_"):
            # CAD turntable upper surface and the two upright guides. Allow
            # a 92 mm flange to pass between the rails from above.
            side=body.get("name").split("_")[-1]
            top=.003 if side=="left" else .002
            for name,pos,size in (
                ("tray",(0,0,top-.007),(.074,.059,.007)),
                ("inner",(0,-.060,top+.030),(.020,.012,.030)),
                ("outer",(0,.060,top+.030),(.020,.012,.030))):
                ET.SubElement(body,"geom",name=f"store_{side}_{name}",type="box",
                              pos=" ".join(map(str,pos)),size=" ".join(map(str,size)),
                              friction="1.1 .006 .001",solref=".009 1",priority="5",group="3")
        elif body.get("name")=="base_link" and boxes:
            # Do not let the original combined chassis AABB cover the trays.
            lo,hi=np.min(boxes,axis=0),np.max(boxes,axis=0)
            # Keep the CAD outside envelope for ground/slope contact. Only
            # free units and other dynamic objects see the recessed deck.
            ET.SubElement(body,"geom",name="chassis_terrain",type="box",
                          pos=" ".join(map(str,(hi+lo)/2)),size=" ".join(map(str,(hi-lo)/2)),group="3")
            lo[1]=-.073
            ET.SubElement(body,"geom",name="chassis_deck",type="box",pos=" ".join(map(str,(hi+lo)/2)),
                          size=" ".join(map(str,(hi-lo)/2)),group="3")
        elif body.get("name")=="Link_6" and boxes:
            # The wrist includes a narrow stereo camera bracket spanning X.
            # Its overall AABB filled the open space under the camera and
            # hit the central platform lip while the real gripper was clear.
            for i,(lo,hi) in enumerate(zip(boxes[::2],boxes[1::2])):
                ET.SubElement(body,"geom",name=f"wrist_collision_{i}",type="box",
                              pos=" ".join(map(str,(lo+hi)/2)),size=" ".join(map(str,(hi-lo)/2)),group="3")
        elif boxes:
            lo, hi = np.min(boxes, axis=0), np.max(boxes, axis=0)
            ET.SubElement(body, "geom", type="box", pos=" ".join(map(str, (hi+lo)/2)),
                          size=" ".join(map(str, (hi-lo)/2)), group="3")
    for g in xml.find("worldbody").iter("geom"):
        terrain_only=g.get("name")=="chassis_terrain"
        deck=g.get("name","").startswith("store_") or g.get("name")=="chassis_deck"
        g.set("contype", "0" if terrain_only else str(2 << index))
        g.set("conaffinity", "1" if terrain_only else str((0 if deck else 1) | 8 | (4 >> index)))
    for actuator in xml.find("actuator"):
        if actuator.get("name","").startswith("Joint_gripper_"):
            actuator.attrib.update(kp="1300",kv="12",forcerange="-40 40")
    add_robot_armor(xml,False)
    return mj.MjSpec.from_string(ET.tostring(xml, encoding="unicode"))


def build(two=False, start=(2., -6., -.14),player_vehicle=None,opponent_vehicle=None):
    spec = mj.MjSpec.from_file(str(practice_arena()))
    spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
    spec.memory = 64 * 1024 * 1024
    profiles=[resolve_vehicle(player_vehicle,"player")[0]]
    if two:
        profiles.append(resolve_vehicle(opponent_vehicle,"opponent")[0])
    for i,profile in enumerate(profiles):
        child = proxy_robot(i,profile["id"])
        child.memory = spec.memory
        frame = spec.worldbody.add_frame()
        position=np.array([6.8,-2.45,-.045] if i else start,dtype=float)
        if profile["layout"]=="heavy_42mm":
            position[2]+=.16
        frame.pos=position
        spec.attach(child, prefix="bot/" if i else "robot/", frame=frame)
    if two:
        target = mj.MjSpec.from_string(fixture_xml())
        target.option.timestep = .001
        target.option.cone = spec.option.cone
        target.option.integrator = spec.option.integrator
        target.memory = spec.memory
        spec.attach(target, prefix="field/", frame=spec.worldbody.add_frame())
        if profiles[0]["layout"]=="arm_v8":
            spec.add_equality(name="train_grasp",type=mj.mjtEq.mjEQ_WELD,
                          name1="robot/Link_6",name2=f"field/part{TRAIN_CELL}",
                          objtype=mj.mjtObj.mjOBJ_BODY,active=0,
                          data=[0.,0.,0.,*TRAIN_OFFSET,*TRAIN_QUAT,.2],
                          solref=[.018,1.])
        for i,profile in enumerate(profiles):
            if profile["layout"]!="heavy_42mm": continue
            ammo=mj.MjSpec.from_string(projectile_xml())
            ammo.option.timestep=.001
            ammo.option.cone=spec.option.cone
            ammo.option.integrator=spec.option.integrator
            spec.attach(ammo,prefix="ammo/" if i==0 else "ammo_bot/",frame=spec.worldbody.add_frame())
    model = spec.compile()
    # Two physics steps per control cycle. Full-resolution MJCF keeps its own settings.
    model.opt.timestep = .002 if any(profile["layout"]=="heavy_42mm" for profile in profiles) else .004
    for i,profile in enumerate(profiles):
        prefix = "bot/" if i else "robot/"
        wheels=HEAVY_WHEELS if profile["layout"]=="heavy_42mm" else ["wheel_"+w for w in ("A0","B1","B2","A3")]
        for w in wheels:
            tire = model.geom(prefix + w + "_tire")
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
    ids={}
    for prefix,offset in (("robot/",0),("bot/",21)):
        mapping=HEAVY_LINKS if is_heavy(model,prefix) else links
        ids.update({model.body(prefix+name).id:offset+i for i,name in mapping.items()})
    ids.update({model.body(f"field/part{k}").id:k for k in range(43,75)})
    if is_heavy(model,"robot/"):
        ids.update({model.body(f"ammo/ball{i}").id:BALL_WIRE_START+i for i in range(BALL_COUNT)})
    if is_heavy(model,"bot/"):
        ids.update({model.body(f"ammo_bot/ball{i}").id:BALL_WIRE_START+BALL_COUNT+i for i in range(BALL_COUNT)})
    return ids


def is_heavy(model,prefix):
    return mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,prefix+"Joint_yaw")>=0


def make_driver(model,prefix):
    return HeavyDrive(model,prefix) if is_heavy(model,prefix) else Drive(model,prefix)

class Drive(cc.CarController):
    """Engineering controls and load-dependent Mecanum drive."""
    def __init__(self, model, prefix):
        super().__init__(model, prefix)
        self.heavy=False
        wheels=["wheel_"+name for name in ("A0","B1","B2","A3")]
        self.configure_chassis(model,prefix,wheels,.06,[1,1,1,1],[-1,1,1,-1],[1,-1,1,-1],.417,[0,-1,0])
        self.joint_q = model.jnt_qposadr[model.actuator_trnid[self.arm_acts,0]]
        self.grip = [model.actuator(prefix+"Joint_gripper_"+s+"_act").id for s in ("up","down")]

    def configure_chassis(self,model,prefix,wheels,radius,spin,strafe,sides,lever,up):
        self.base = model.body(prefix+"base_link").id
        self.q = model.joint(prefix+"root").qposadr[0]
        self.v = model.joint(prefix+"root").dofadr[0]
        self.wheels = [model.body(prefix+name).id for name in wheels]
        self.radius,self.spin,self.strafe,self.sides,self.lever=radius,spin,strafe,sides,lever
        self.local_up=np.array(up)
        self.loads = np.zeros(4)
        self.wrench = np.zeros(6)
        self.wheel_index = {model.geom(prefix+w+"_tire").id:i for i,w in enumerate(wheels)}
        self.mass = model.body_subtreemass[self.base]
        self.heading = 0.
        self.patrol = 1
        self.grip_target = 0.
        self.chassis=WheelDrive(self)

    def reset_pose(self, data):
        for a, angle in zip(self.arm_acts, STOW):
            data.qpos[self.model.jnt_qposadr[self.model.actuator_trnid[a,0]]] = angle
            data.ctrl[a] = angle

    def held_targets(self,data):
        return data.qpos[self.joint_q].copy()

    def apply(self, data, keys, joints, grip=None):
        self.keys, self.joints = keys, joints
        self.movement(data,keys)
        for i,(a,angle) in enumerate(zip(self.arm_acts,joints)):
            if self.model.actuator_ctrllimited[a]:
                lo, hi = self.model.actuator_ctrlrange[a]
                angle=min(hi, max(lo, angle))
            if i==4:
                angle=data.ctrl[a]+np.clip(angle-data.ctrl[a],-.012,.012)
            data.ctrl[a] = angle
        self.grip_target = (.040 if keys & 64 else 0.) if grip is None else float(np.clip(grip,0.,.035))
        increment=.12*.008
        data.ctrl[self.grip] += np.clip(self.grip_target-data.ctrl[self.grip],-increment,increment)

    def movement(self,data,keys):
        f = int(bool(keys & cc.KEY_W)) - int(bool(keys & cc.KEY_S))
        l = int(bool(keys & cc.KEY_A)) - int(bool(keys & cc.KEY_D))
        r = int(bool(keys & cc.KEY_Q)) - int(bool(keys & cc.KEY_E))
        scale = max(1., math.hypot(f, l))
        power=self.chassis.power
        self.chassis.sprinting=bool(keys & cc.KEY_SPRINT and (f or l) and self.chassis.enabled and not power.remaining and power.energy>0.)
        boost=1.+.65*min(1.,power.fraction/.12) if self.chassis.sprinting else 1.
        self.drive(data, f*.95*boost/scale, l*.80*boost/scale, r*1.8)

    def auto(self, data):
        x,y = data.qpos[self.q:self.q+2]
        if x >= 8.08:
            self.patrol = -1
        if x <= 6.73:
            self.patrol = 1
        self.heading = 0.
        self.drive(data, .53*self.patrol, max(-.6,min(.6, 3*(-2.45-y))), 0.)

    def drive(self, d, vx, vy, wz):
        self.chassis.drive(d,vx,vy,wz)


class HeavyDrive(Drive):
    """Four-wheel heavy chassis with independently actuated turret axes."""
    def __init__(self,model,prefix):
        self.model=model
        self.heavy=True
        self.wheel_acts=[model.actuator(prefix+f"Joint_wheel{i}_act").id for i in range(1,5)]
        self.arm_acts=[model.actuator(prefix+"Joint_"+name+"_act").id for name in ("yaw","pitch")]
        self.joint_q=model.jnt_qposadr[model.actuator_trnid[self.arm_acts,0]]
        self.configure_chassis(model,prefix,HEAVY_WHEELS,.0762,[-1,1,-1,1],[-1,1,1,-1],[1,1,-1,-1],.465,[0,0,1])

    def reset_pose(self,data):
        data.qpos[self.joint_q]=HEAVY_HOME
        data.ctrl[self.arm_acts]=HEAVY_HOME

    def apply(self,data,keys,joints,grip=None):
        self.movement(data,keys)
        yaw,pitch=joints[:2]
        data.ctrl[self.arm_acts[0]]=HEAVY_HOME[0]+yaw
        lo,hi=self.model.actuator_ctrlrange[self.arm_acts[1]]
        data.ctrl[self.arm_acts[1]]=np.clip(pitch,lo,hi)

    def held_targets(self,data):
        return data.qpos[self.joint_q]-HEAVY_HOME

    def aim_at(self,data,origin,target):
        delta=target-origin
        distance=np.linalg.norm(delta[:2])
        yaw=self._yaw(data.qpos[self.q+3:self.q+7])-math.atan2(delta[1],delta[0])
        current=data.qpos[self.joint_q[0]]-HEAVY_HOME[0]
        yaw=current+math.remainder(yaw-current,math.tau)
        pitch=math.atan2(delta[2]+.5*9.81*(distance/16.)**2,max(.1,distance))
        lo,hi=self.model.actuator_ctrlrange[self.arm_acts[1]]
        pitch=float(np.clip(pitch,lo,hi))
        data.ctrl[self.arm_acts]=[HEAVY_HOME[0]+yaw,pitch]
        return distance<9. and abs(yaw-current)<.045 and abs(pitch-data.qpos[self.joint_q[1]])<.045

