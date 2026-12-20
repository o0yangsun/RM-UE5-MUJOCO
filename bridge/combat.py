"""RoboMaster 2027 two-vehicle training referee and armor geometry."""
import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

ARMOR_BIT=256
ARMOR_DAMAGE=200
MIN_NORMAL_SPEED=8.
ARMOR_INTERVAL=.2
META_START=100


def armor_mounts(heavy):
    """Four small armor modules, local X is the active face normal."""
    if heavy:
        centers=((.310,0,.105),(0,.285,.105),(-.310,0,.105),(0,-.285,.105))
        normals=((1,0,0),(0,1,0),(-1,0,0),(0,-1,0))
        up=np.array([0.,0.,1.])
    else:
        centers=((.345,-.06,0),(0,-.06,.305),(-.307,-.06,0),(0,-.06,-.305))
        normals=((1,0,0),(0,0,1),(-1,0,0),(0,0,-1))
        up=np.array([0.,-1.,0.])
    for center,normal in zip(centers,normals):
        normal=np.asarray(normal,dtype=float)
        tangent=np.cross(up,normal)
        quat=np.empty(4)
        mj.mju_mat2Quat(quat,np.column_stack((normal,tangent,up)).ravel())
        yield center,quat


def add_robot_armor(xml,heavy):
    base=xml.find('.//body[@name="base_link"]')
    for i,(position,quat) in enumerate(armor_mounts(heavy)):
        ET.SubElement(base,"geom",name=f"armor{i}",type="box",pos=" ".join(map(str,position)),
                      quat=" ".join(map(str,quat)),size=".009 .0725 .0325",contype=str(ARMOR_BIT),
                      conaffinity="128",friction=".25 .003 .001",solref=".006 .8")


class Referee:
    """Damage, team totals, core rewards and a training-round result."""
    def __init__(self,model,field,drivers):
        self.model=model
        self.field=field
        self.drivers=drivers
        self.max_hp=[600 if driver.heavy else 400 for driver in drivers]
        self.hp=self.max_hp.copy()
        self.damage=[0,0]
        self.hits=[0,0]
        self.shots=[0,0]
        self.kills=[0,0]
        self.heat=[0.,0.]
        self.overheated=[False,False]
        self.base_hp=[10000,10000]
        self.post_hp=[1000,1000]
        self.post_owner=[0,1]
        self.control=[0,0]
        self.coins=[0,0]
        self.income=[0,0]
        self.defense=[0.,0.]
        self.assembly=[[0,0,0],[0,0,0]]
        self.seen=[0,0]
        self.last_tick=0.
        self.last_income=0
        self.result=-1 # -1 running, 0 red, 1 blue, 2 draw
        self.last_shot=[-100.,-100.]
        self.received=[-100.,-100.]
        self.hit_plate=[-1,-1]
        self.last_hit={}
        self.targets={}
        for team,prefix in enumerate(("robot/","bot/")):
            for i in range(4):
                gid=model.geom(prefix+f"armor{i}").id
                self.targets[gid]=(team,"robot",i)
        for side in range(2):
            for i in range(3):
                gid=model.geom(f"field/postarmor{side}_{i}").id
                self.targets[gid]=(1-side,"post",i)
            for i in range(6):
                gid=model.geom(f"field/basearmor{side}_{i}").id
                self.targets[gid]=(1-side,"base",i)

    def alive(self,team):
        return self.hp[team]>0 and self.result<0

    def can_fire(self,team):
        return self.alive(team) and not self.overheated[team]

    def fired(self,team,now):
        self.shots[team]+=1
        self.last_shot[team]=now
        self.heat[team]+=100.
        if self.heat[team]>300.:
            self.overheated[team]=True

    def strike(self,data,attacker,geom,velocity,point):
        target=self.targets.get(geom)
        if target is None or self.result>=0:
            return False
        team,kind,plate=target
        if kind=="post":
            owner=self.post_owner[team]
        else:
            owner=team
        if attacker==owner or data.time-self.last_shot[attacker]>4.:
            return False
        rotation=data.geom_xmat[geom].reshape(3,3)
        outward=rotation[:,0]
        target_velocity=np.zeros(6)
        mj.mj_objectVelocity(self.model,data,mj.mjtObj.mjOBJ_GEOM,geom,target_velocity,0)
        face_velocity=target_velocity[3:]+np.cross(target_velocity[:3],point-data.geom_xpos[geom])
        speed=-float((velocity-face_velocity)@outward)
        if speed<=MIN_NORMAL_SPEED or (point-data.geom_xpos[geom])@outward<-.001:
            return False
        if data.time-self.last_hit.get(geom,-100.)<ARMOR_INTERVAL:
            return False
        if kind=="base" and (self.post_owner[team]==team or self.field.base[1-team]<.99):
            return False
        health=self.hp if kind=="robot" else self.base_hp if kind=="base" else self.post_hp
        if health[team]<=0:
            return False
        damage=min(health[team],round(ARMOR_DAMAGE*(1-self.defense[owner])))
        health[team]-=damage
        self.damage[attacker]+=damage
        self.hits[attacker]+=1
        self.last_hit[geom]=data.time
        if kind=="robot":
            self.received[team]=data.time
            self.hit_plate[team]=plate
            if health[team]==0:
                self.kills[attacker]+=1
        elif kind=="post" and health[team]==0:
            self.post_owner[team]=attacker
            self.post_hp[team]=500
            self.field.stop[1-team]=True
            self.field.open[1-team]=self.post_owner[team]!=team
        elif kind=="base" and health[team]==0:
            self.result=attacker
        print(f"[referee] {'RED' if attacker==0 else 'BLUE'} hit {kind} {team} plate {plate} at {speed:.1f} m/s damage={damage} remaining={health[team]}",flush=True)
        return True

    def update(self,data):
        now=data.time
        dt=max(0.,now-self.last_tick) if self.last_tick else 0.
        self.last_tick=now
        for team in range(2):
            self.heat[team]=max(0.,self.heat[team]-100.*dt)
            if self.heat[team]==0.:
                self.overheated[team]=False
            side=1-team
            if self.field.completed[side]>self.seen[side]:
                self.seen[side]=self.field.completed[side]
                level=self.field.level[side]
                self.assembly[team][level-1]+=1
                self.income[team]+=(40,20,20)[level-1] if self.assembly[team][level-1]==1 else (4,8,12)[level-1]
                if self.drivers[team].heavy:
                    maximum=max(self.max_hp[team],(450,500,600)[level-1])
                    if self.hp[team]>0:
                        self.hp[team]+=maximum-self.max_hp[team]
                    self.max_hp[team]=maximum
                if level==3:
                    self.defense[team]=.25
        if self.field.started is None or self.result>=0:
            return
        elapsed=max(0.,now-self.field.started)
        period=int(elapsed//10)
        if period>self.last_income:
            for team in range(2):
                self.coins[team]+=(period-self.last_income)*self.income[team]
            self.last_income=period
        if self.post_owner[0]==self.post_owner[1]:
            self.control[self.post_owner[0]]+=dt
        if self.field.left==0:
            red=(round(self.control[0]),self.damage[0],self.hp[0])
            blue=(round(self.control[1]),self.damage[1],self.hp[1])
            self.result=0 if red>blue else 1 if blue>red else 2

    def aim_target(self,data,team,origin):
        candidates=[data.geom_xpos[g] for g,(owner,kind,_) in self.targets.items() if kind=="robot" and owner==team]
        return min(candidates,key=lambda p:np.linalg.norm(p-origin))

    def records(self,data):
        # Non-spatial metadata uses the ordinary position fields as scalar
        # values. The same coordinate transform is inverted as cm in UE.
        def record(identifier,flags,values):
            x,y,z=values
            return identifier,flags,(x*.01,-y*.01,z*.01),(1.,0.,0.,0.)
        rows=[]
        for team in range(2):
            flash=self.hit_plate[team]+1 if data.time-self.received[team]<.20 else 0
            rows.append(record(100+team,1|(flash<<1),(self.hp[team],self.max_hp[team],self.damage[team])))
            rows.append(record(102+team,1|(int(self.overheated[team])<<1),(self.shots[team],self.hits[team],round(self.heat[team]))))
            rows.append(record(104+team,1|(self.kills[team]<<1),(self.base_hp[team],self.post_hp[team],int(self.control[team]))))
            side=1-team
            stage=self.field.stage[side]
            phase=self.field.phase[side]
            limit=(0,1,3)[self.field.level[side]-1]
            if phase:
                stage=(self.field.LIFTED,self.field.FLIPPED,self.field.ALIGNED)[phase-1] if phase<=limit else self.field.RECOVERING
            moving=self.field.motion[side]<1 and stage!=self.field.RECOVERING
            q=math.degrees(data.qpos[self.field.axis_q[side][2]])
            rows.append(record(106+side,1|(stage<<1)|(int(moving)<<5), (q,self.field.level[side],self.coins[team])))
        rows.append(record(108,1|((self.result+1)<<1), (self.post_owner[0],self.post_owner[1],0)))
        return rows
