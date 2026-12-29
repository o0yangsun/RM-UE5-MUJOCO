"""RoboMaster 2027 two-vehicle training referee and armor geometry."""
import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from field_layout import ORIGINS, FRAME

ARMOR_BIT=256
ARMOR_DAMAGE=200
MIN_NORMAL_SPEED=8.
ARMOR_INTERVAL=.2
META_START=100


def armor_mounts(heavy):
    """Four small armor modules, local X is the active face normal."""
    if heavy:
        centers=((.277459,.001602,.105982),(-.000076,.218147,.081982),(-.276076,.002148,.105982),(-.000076,-.213852,.081982))
        normals=((.965924,0,.258825),(0,.965924,.258825),(-.965926,0,.258818),(0,-.965926,.258818))
        up=np.array([0.,0.,1.])
    else:
        centers=((.345,-.06,0),(0,-.06,.305),(-.307,-.06,0),(0,-.06,-.305))
        normals=((1,0,0),(0,0,1),(-1,0,0),(0,0,-1))
        up=np.array([0.,-1.,0.])
    for center,normal in zip(centers,normals):
        normal=np.asarray(normal,dtype=float)
        normal/=np.linalg.norm(normal)
        tangent=np.cross(up,normal)
        tangent/=np.linalg.norm(tangent)
        up_axis=np.cross(normal,tangent)
        quat=np.empty(4)
        mj.mju_mat2Quat(quat,np.column_stack((normal,tangent,up_axis)).ravel())
        yield np.asarray(center)-normal*.005,quat


def add_robot_armor(xml,heavy):
    base=xml.find('.//body[@name="base_link"]')
    for i,(position,quat) in enumerate(armor_mounts(heavy)):
        ET.SubElement(base,"geom",name=f"armor{i}",type="box",pos=" ".join(map(str,position)),
                      quat=" ".join(map(str,quat)),size=".005 .0705 .0715",contype=str(ARMOR_BIT),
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
        self.speed_until=[-1.,-1.]
        self.permanent=[False,False]
        self.clock=0.
        self.cool_tick=None
        self.base_hp=[10000,10000]
        self.post_hp=[1000,1000]
        self.post_owner=[0,1]
        self.control=[0,0]
        self.coins=[800,800]
        self.income=[0,0]
        self.ammo=[0,0]
        self.purchased=[0,0]
        self.ammo_due=[None,None]
        self.heal_due=[None,None]
        self.local_shop=[False,False]
        self.defense=[0.,0.]
        self.assembly=[[0,0,0,0],[0,0,0,0]]
        self.seen_events=0
        self.revive_required=[0.,0.]
        self.revive_progress=[0.,0.]
        self.instant_revivals=[0,0]
        self.weak=[False,False]
        self.invulnerable_until=[-1.,-1.]
        self.revived_at=[-100.,-100.]
        self.paid_revive=[False,False]
        self.boost_until=[-1.,-1.]
        self.disengage_until=[-1.,-1.]
        self.heal_credit=[0.,0.]
        self.level=[10 if driver.heavy else 1 for driver in drivers]
        self.last_minute=0
        # Each team owns its own post and base at kickoff. Temporary control
        # tracks occupied gain zones independently of the physical post owner.
        self.zone_control=[[0,1],[0,1]]
        self.zone_complete=[[True,True],[True,True]]
        self.zone_progress=np.zeros((2,2))
        self.zone_clear=np.zeros((2,2))
        self.fort_progress=[0.,0.]
        self.fort_last=[-10.,-10.]
        self.zone=[0,0]
        self.central=[None,None]
        self.reserve_spent=[0,0]
        self.reserve=[0,0]
        self.bonus_cooling=[0,0]
        self.protection=[0.,0.]
        self.control_accumulator=0.
        self.zone_points=[[(ORIGINS[45-zone][:2],FRAME[:2,:2]@np.array([(2*zone-1)*.70,0.])) for zone in range(2)],
                          [(np.array([(2*zone-1)*11.624,0.]),np.array([(2*zone-1)*7.45,0.])) for zone in range(2)]]
        self.last_tick=None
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
        return (self.alive(team) and not self.overheated[team] and not self.weak[team]
                and (not self.field.competition or not self.drivers[team].heavy or self.ammo[team]>0 or self.reserve[team]>=10)
                and not self.permanent[team] and self.clock>=self.speed_until[team])

    def rested(self,t,now):
        return self.alive(t) and now-max(self.last_shot[t],self.received[t],self.revived_at[t])>=6

    def order(self,t,now,heal=False):
        if not self.field.competition or self.field.started is None or not self.alive(t):
            return False
        if heal:
            cost=50+math.ceil((420-self.field.left)/3)
            if (not self.rested(t,now) or self.heal_due[t] is not None or
                    self.hp[t]>=self.max_hp[t] or self.coins[t]<cost):
                return False
            self.heal_due[t]=now+6
        else:
            local=self.local_shop[t] and not self.weak[t]
            cost,count=(10,1) if local else (150,10)
            if (not self.drivers[t].heavy or self.coins[t]<cost or self.purchased[t]+count>100
                    or not local and (not self.rested(t,now) or self.ammo_due[t] is not None)):
                return False
            self.purchased[t]+=count
            if local:
                self.ammo[t]+=count
            else:
                self.ammo_due[t]=now+6
        self.coins[t]-=cost
        return True

    def logistics(self,team):
        return .5+self.base_hp[team]/20000.

    def in_supply(self,data,team):
        sign=2*team-1
        return np.linalg.norm(data.xpos[self.drivers[team].base,:2]-sign*np.array([13.201,6.553]))<1.4

    def in_own_zone(self,data,team):
        p=data.xpos[self.drivers[team].base,:2]
        sign=2*team-1
        return self.in_supply(data,team) or np.linalg.norm(p-[sign*11.624,0])<1.7 or self.in_owned_post(data,team)

    def in_owned_post(self,data,team):
        p=data.xpos[self.drivers[team].base,:2]
        return any(
            self.zone_control[0][j]==team and self.zone_complete[0][j] and np.linalg.norm(p-ORIGINS[45-j][:2])<1.15 for j in range(2))

    def die(self,team,now):
        self.heal_due[team]=None
        self.drivers[team].chassis.power.death(now)
        self.boost_until[team]=-1.
        self.heat[team]=0.
        self.overheated[team]=False
        self.weak[team]=False
        self.heal_credit[team]=0.
        self.revive_progress[team]=0.
        raw=10+(420-self.field.left)/10+20*self.instant_revivals[team]
        self.revive_required[team]=math.floor(raw/self.logistics(team)+.5)
        side=1-team
        self.disengage_until[team]=-1.
        if ((self.field.sync_owner is None and self.field.mounted[side] is not None and self.field.stage[side]!=self.field.RECOVERING) or self.field.sync_owner==side):
            self.disengage_until[team]=now+15.
            self.field.abort_at[side]=now+15.

    def revive(self,team,now,paid=False):
        self.hp[team]=self.max_hp[team] if paid else max(1,self.max_hp[team]//10)
        self.revived_at[team]=now
        self.paid_revive[team]=paid
        self.weak[team]=True
        self.invulnerable_until[team]=now+(3 if paid else 30)
        self.boost_until[team]=now+4 if paid else -1.
        self.revive_progress[team]=self.revive_required[team]=0.

    def revive_cost(self,team):
        return math.ceil((420-self.field.left)/60)*80+20*self.level[team]

    def buy_revive(self,team,now):
        cost=self.revive_cost(team)
        if self.hp[team]>0 or self.result>=0 or self.coins[team]<cost or self.revive_required[team]<=0:
            return False
        self.coins[team]-=cost
        self.instant_revivals[team]+=1
        self.revive(team,now,True)
        return True

    def fired(self,team,now,speed=16.):
        # Relative muzzle speed, excluding chassis and turret motion.
        if speed>18.:
            self.permanent[team]=True
        elif speed>16.5:
            self.speed_until[team]=now+15.
        if self.field.competition:
            if self.reserve[team]>=10:
                self.reserve_spent[team]+=10
                self.reserve[team]-=10
            else:
                self.ammo[team]=max(0,self.ammo[team]-1)
        self.shots[team]+=1
        self.last_shot[team]=now
        self.heat[team]+=100.
        if self.heat[team]>=500.:
            self.permanent[team]=True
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
        if kind=="robot" and (data.time<self.invulnerable_until[team] or self.drivers[team].heavy and self.in_supply(data,team)):
            return False
        if kind=="base" and ((self.zone_control[0][team]==team and self.zone_complete[0][team]) or self.field.base[1-team]<.99):
            return False
        health=self.hp if kind=="robot" else self.base_hp if kind=="base" else self.post_hp
        if health[team]<=0:
            return False
        defense=self.defense[owner]
        if kind=="robot":
            defense=max(defense,self.protection[team])
            if self.zone[team]==7:
                defense-=1.
        damage=min(health[team],math.floor(ARMOR_DAMAGE*(1-defense)+.5))
        health[team]-=damage
        self.damage[attacker]+=damage
        self.hits[attacker]+=1
        self.last_hit[geom]=data.time
        if kind=="robot":
            self.received[team]=data.time
            self.hit_plate[team]=plate
            if health[team]==0:
                self.kills[attacker]+=1
                self.die(team,data.time)
        elif kind=="post" and health[team]==0:
            self.post_owner[team]=attacker
            self.zone_control[0][team]=attacker
            self.zone_complete[0][team]=True
            self.zone_progress[0,team]=self.zone_clear[0,team]=0.
            self.post_hp[team]=500
            self.field.stop[1-team]=True
            if not self.field.competition:
                self.field.open[1-team]=self.post_owner[team]!=team
        elif kind=="base" and health[team]==0:
            self.result=attacker
        print(f"[referee] {'RED' if attacker==0 else 'BLUE'} hit {kind} {team} plate {plate} at {speed:.1f} m/s damage={damage} remaining={health[team]}",flush=True)
        return True

    def update_buffs(self,data):
        """Two separate central cards. Position proxies use figure 5-23."""
        for i,sign in enumerate((-1,1)):
            active=[t for t in (0,1) if self.alive(t) and not self.weak[t] and
                    np.linalg.norm(data.xpos[self.drivers[t].base,:2]-[sign*.70,-sign*.70])<.76]
            if self.central[i] not in active:
                self.central[i]=active[0] if len(active)==1 else None
        for t in (0,1):
            pos=data.xpos[self.drivers[t].base,:2]*(2*t-1)
            zone=0
            if self.alive(t) and not self.weak[t]:
                if self.in_supply(data,t):
                    zone=1
                elif np.linalg.norm(pos-[11.624,0])<1.7:
                    zone=2
                elif self.in_owned_post(data,t):
                    zone=3
                elif np.linalg.norm(pos-[12.65,-4.7])<1.3:
                    zone=4
                elif t in self.central:
                    zone=5
                elif self.drivers[t].heavy and self.zone_control[0][t]!=t and np.linalg.norm(pos-[7.45,0])<1.:
                    zone=6
                elif self.field.left<=240 and self.zone_control[0][1-t]==t and np.linalg.norm(pos+[7.45,0])<1.:
                    zone=7
            self.zone[t]=zone
            self.protection[t]=.50 if zone in (2,4,6) else .25 if zone==5 else 0.
            self.local_shop[t]=zone in (1,2,3,4)
            lost=10000-self.base_hp[t]
            self.bonus_cooling[t]=min(75,lost//80) if zone==6 else 0
            self.reserve[t]=max(0,min(500,100+lost//15)-self.reserve_spent[t]) if zone==6 else 0

    def update(self,data):
        now=data.time
        dt=max(0.,now-self.last_tick) if self.last_tick is not None else 0.
        self.last_tick=now
        if self.result>=0:
            return
        if self.field.competition and self.field.started is not None:
            self.update_buffs(data)
        self.clock=now
        tick=math.floor(now*10+1e-8)
        cycles=0 if self.cool_tick is None else max(0,tick-self.cool_tick)
        self.cool_tick=tick
        for team in range(2):
            if self.field.competition:
                if self.ammo_due[team] is not None and now>=self.ammo_due[team]:
                    self.ammo[team]+=10
                    self.ammo_due[team]=None
                if self.heal_due[team] is not None and now>=self.heal_due[team]:
                    if self.alive(team):
                        self.hp[team]=min(self.max_hp[team],self.hp[team]+round(.6*self.max_hp[team]))
                    self.heal_due[team]=None
            self.heat[team]=max(0.,self.heat[team]-(10.+self.bonus_cooling[team]/10)*cycles)
            if self.heat[team]==0.:
                self.overheated[team]=False
            if self.hp[team]==0 and self.revive_required[team]>0:
                self.revive_progress[team]+=dt*(4 if self.base_hp[team]<4000 or self.in_supply(data,team) else 1)
                if self.revive_progress[team]>=self.revive_required[team] and self.result<0:
                    self.revive(team,now)
            elif self.weak[team] and (now>=self.revived_at[team]+3 if self.paid_revive[team] else self.in_own_zone(data,team)):
                self.weak[team]=False
                self.invulnerable_until[team]=min(self.invulnerable_until[team],max(now,self.revived_at[team]+10) if not self.paid_revive[team] else now)
            elif self.alive(team) and not self.weak[team] and self.hp[team]<self.max_hp[team]:
                rate=.25 if self.field.left<=180 and now-max(self.last_shot[team],self.received[team])>=6 else .10
                gain=1. if self.in_supply(data,team) else .5 if self.in_owned_post(data,team) else 0.
                self.heal_credit[team]+=dt*rate*gain*self.max_hp[team]*self.logistics(team)
                whole=int(self.heal_credit[team])
                self.hp[team]=min(self.max_hp[team],self.hp[team]+whole)
                self.heal_credit[team]-=whole
        for side,level in self.field.events[self.seen_events:]:
            team=1-side
            self.assembly[team][level-1]+=1
            self.income[team]+=(40,20,20,40)[level-1] if self.assembly[team][level-1]==1 else (4,8,12,0)[level-1]
            if self.drivers[team].heavy:
                self.level[team]=max(self.level[team],(5,7,10,10)[level-1])
                maximum=max(self.max_hp[team],(450,500,600,600)[level-1])
                if self.hp[team]>0:
                    self.hp[team]+=maximum-self.max_hp[team]
                self.max_hp[team]=maximum
            if level>=3:
                self.defense[team]=max(self.defense[team],.25 if level==3 else .50)
        self.seen_events=len(self.field.events)
        if self.field.started is None or self.result>=0:
            return
        elapsed=max(0.,now-self.field.started)
        minute=min(6,int(elapsed//60))
        for i in range(self.last_minute+1,minute+1):
            for team in range(2):
                self.coins[team]+=300 if i==6 else 100
        self.last_minute=minute
        period=int(elapsed//10)
        if period>self.last_income:
            for team in range(2):
                self.coins[team]+=(period-self.last_income)*self.income[team]
            self.last_income=period
        # Occupation thresholds are seconds long. Evaluating at 20 Hz keeps
        # the same accumulated simulation time while reducing Python work.
        self.control_accumulator+=dt
        if self.control_accumulator>=.05 or self.field.left==0:
            self.update_control(data,self.control_accumulator)
            self.control_accumulator=0.
        for team in range(2):
            enemy=1-team
            if self.zone[team]==7:
                self.fort_progress[enemy]+=dt
                self.fort_last[enemy]=now
                if self.fort_progress[enemy]>=10.:
                    self.field.open[1-enemy]=True
            elif now-self.fort_last[enemy]>3.:
                self.fort_progress[enemy]=0.
        if self.field.left==0:
            red=(int(self.control[0]),self.damage[0],self.hp[0])
            blue=(int(self.control[1]),self.damage[1],self.hp[1])
            self.result=0 if red>blue else 1 if blue>red else 2

    def update_control(self,data,dt):
        for kind in range(2):
            for zone in range(2):
                points=self.zone_points[kind][zone]
                active=[self.alive(t) and not self.weak[t] and any(np.linalg.norm(data.xpos[self.drivers[t].base,:2]-point)<1.0 for point in points) for t in range(2)]
                current=self.zone_control[kind][zone]
                if active[0] and active[1]:
                    continue
                if active[1-current]:
                    self.zone_progress[kind,zone]+=dt
                    if self.zone_progress[kind,zone]>=5.:
                        self.zone_control[kind][zone]=1-current
                        self.zone_complete[kind][zone]=False
                        self.zone_progress[kind,zone]=self.zone_clear[kind,zone]=0.
                else:
                    self.zone_progress[kind,zone]=max(0.,self.zone_progress[kind,zone]-dt)
                current=self.zone_control[kind][zone]
                if not self.zone_complete[kind][zone] and (kind==0 or current==zone):
                    self.zone_clear[kind,zone]=0. if active[1-current] else self.zone_clear[kind,zone]+dt
                    if self.zone_clear[kind,zone]>=5.:
                        self.zone_complete[kind][zone]=True
        for kind,rate in ((0,1),(1,3)):
            if self.zone_control[kind][0]==self.zone_control[kind][1]:
                self.control[self.zone_control[kind][0]]+=dt*rate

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
            rows.append(record(118+team,1|(self.zone[team]<<1),
                               (100*max(self.defense[team],self.protection[team]),self.reserve[team]//10,self.bonus_cooling[team])))
            status=1|(int(self.local_shop[team])<<1)|(int(self.rested(team,data.time))<<2)
            due=lambda stamp: max(0.,stamp-data.time) if stamp is not None else 0.
            rows.append(record(116+team,status|(self.purchased[team]<<3),
                               (self.ammo[team],due(self.ammo_due[team]),due(self.heal_due[team]))))
            chassis=self.drivers[team].chassis
            power=chassis.power
            bits=(1 | (int(chassis.sprinting and not power.remaining)<<1)
                  | (int(power.cap_w<-.1)<<2) | (int(power.cap_w>.1)<<3)
                  | (int(power.limit>power.LIMIT_W)<<4) | (math.ceil(power.remaining*10)<<5)
                  | (int(chassis.tipped)<<11) | (int(chassis.rescuing)<<12)
                  | (int(not chassis.enabled)<<13))
            rows.append(record(114+team,bits,(power.input_w,power.buffer,power.fraction*100)))
            flash=self.hit_plate[team]+1 if data.time-self.received[team]<.20 else 0
            rows.append(record(100+team,1|(flash<<1),(self.hp[team],self.max_hp[team],self.damage[team])))
            rows.append(record(102+team,1|(int(self.overheated[team])<<1)|
                               (int(self.permanent[team])<<2)|(math.ceil(max(0,self.speed_until[team]-data.time)*10)<<3),(self.shots[team],self.hits[team],round(self.heat[team]))))
            rows.append(record(104+team,1|(self.kills[team]<<1),(self.base_hp[team],self.post_hp[team],int(self.control[team]))))
            side=1-team
            stage=self.field.stage[side]
            phase=self.field.phase[side]
            limit=(0,1,3,3)[self.field.level[side]-1]
            if phase:
                stage=(self.field.LIFTED,self.field.FLIPPED,self.field.ALIGNED)[phase-1] if phase<=limit else self.field.RECOVERING
            moving=self.field.motion[side]<1 and stage!=self.field.RECOVERING
            q=math.degrees(data.qpos[self.field.axis_q[side][2]])
            goal=round(math.degrees(self.field.q_goal[side]))+90
            rows.append(record(106+side,1|(stage<<1)|(int(moving)<<5)|(goal<<6), (q,self.field.level[side],self.coins[team])))
            status=1|(int(self.weak[team])<<1)|(int(data.time<self.invulnerable_until[team])<<2)
            rows.append(record(109+team,status,(max(0,self.revive_required[team]-self.revive_progress[team]),self.revive_required[team],self.revive_cost(team))))
            rows.append(record(112+side,1,(self.field.radial_error[side],self.field.angle_error[side],max(0.,self.field.depth[side]*1000))))
        rows.append(record(108,1|((self.result+1)<<1), (self.post_owner[0],self.post_owner[1],0)))
        sync=self.field.sync_owner
        left=max(0.,self.field.sync_deadline-data.time) if self.field.sync_deadline is not None else 45.
        pending=0
        for step in (2,3,5,6):
            times=[self.field.sync_step_times[j].get(step) for j in range(2)]
            if (times[0] is None)!=(times[1] is None):
                window=max(0.,5.-(data.time-next(t for t in times if t is not None)))
                if window<left:
                    pending,left=step,window
        sync_flags=1|(int(self.field.sync_confirmed[0])<<1)|(int(self.field.sync_confirmed[1])<<2)|(pending<<3)|(int(self.field.sync_failed)<<6)
        rows.append(record(111,sync_flags,(-1 if sync is None else sync,left,int(self.field.competition))))
        return rows
