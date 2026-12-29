"""Physical 42 mm training projectile pool for the heavy vehicle."""
import numpy as np
import mujoco as mj

FIRE=1<<18
BALL_COUNT=12
BALL_WIRE_START=75
BALL_RADIUS=.021
BALL_SPEED=16.


def projectile_xml():
    bodies=[]
    locks=[]
    for i in range(BALL_COUNT):
        bodies.append(f'<body name="ball{i}" pos="-60 {i*.12} -8"><freejoint name="ballfree{i}"/><geom name="ballgeom{i}" type="sphere" size="{BALL_RADIUS}" mass=".041" contype="128" conaffinity="127" friction=".25 .003 .001" solref=".006 .8"/></body>')
        locks.append(f'<weld name="park{i}" body1="ball{i}" solref=".008 1"/>')
    return '<mujoco><worldbody>'+''.join(bodies)+'</worldbody><equality>'+''.join(locks)+'</equality></mujoco>'


class ProjectilePool:
    def __init__(self,model,data,referee,team=0):
        self.model=model
        self.referee,self.team=referee,team
        prefix="ammo/" if team==0 else "ammo_bot/"
        self.site=model.site(("robot/" if team==0 else "bot/")+"muzzle").id
        self.bodies=[model.body(prefix+f"ball{i}").id for i in range(BALL_COUNT)]
        self.geoms=[model.geom(prefix+f"ballgeom{i}").id for i in range(BALL_COUNT)]
        self.indices={g:i for i,g in enumerate(self.geoms)}
        self.watch=np.zeros(model.ngeom,dtype=bool)
        self.watch[self.geoms]=True
        joints=[model.joint(prefix+f"ballfree{i}") for i in range(BALL_COUNT)]
        self.q=[j.qposadr[0] for j in joints]
        self.v=[j.dofadr[0] for j in joints]
        self.parks=[model.equality(prefix+f"park{i}").id for i in range(BALL_COUNT)]
        self.born=np.full(BALL_COUNT,-1.)
        self.hit_time=np.full(BALL_COUNT,-1.)
        self.last_fire=-1.
        self.shots=self.hits=0
        self.prior_velocity=np.zeros((BALL_COUNT,3))
        model.geom_contype[self.geoms]=0
        model.geom_conaffinity[self.geoms]=0

    def fire(self,d):
        free=np.flatnonzero(self.born<0)
        if not len(free) or d.time-self.last_fire<.30 or not self.referee.can_fire(self.team):
            return
        i=int(free[0])
        direction=d.site_xmat[self.site].reshape(3,3)[:,2]
        position=d.site_xpos[self.site]+(BALL_RADIUS+.015)*direction
        speed=np.zeros(6)
        mj.mj_objectVelocity(self.model,d,mj.mjtObj.mjOBJ_SITE,self.site,speed,0)
        d.eq_active[self.parks[i]]=0
        d.qpos[self.q[i]:self.q[i]+7]=np.r_[position,[1.,0.,0.,0.]]
        d.qvel[self.v[i]:self.v[i]+6]=np.r_[speed[3:]+BALL_SPEED*direction,[0.,0.,0.]]
        self.model.geom_contype[self.geoms[i]]=128
        self.model.geom_conaffinity[self.geoms[i]]=1|(4 if self.team==0 else 2)|8|16|32|64
        self.born[i]=d.time
        self.hit_time[i]=-1.
        self.last_fire=d.time
        self.shots+=1
        self.referee.fired(self.team,d.time,BALL_SPEED)

    def park(self,d,i):
        d.qpos[self.q[i]:self.q[i]+7]=[-60,i*.12,-8,1,0,0,0]
        d.qvel[self.v[i]:self.v[i]+6]=0.
        self.model.geom_contype[self.geoms[i]]=0
        self.model.geom_conaffinity[self.geoms[i]]=0
        d.eq_active[self.parks[i]]=1
        self.born[i]=-1.

    @property
    def active(self):
        return bool(np.any(self.born>=0))

    def before_step(self,d):
        for i in np.flatnonzero(self.born>=0):
            self.prior_velocity[i]=d.qvel[self.v[i]:self.v[i]+3]

    def inspect_contacts(self,d):
        pairs=d.contact.geom
        # Preserve MuJoCo contact order and indices for force queries.
        for j in np.flatnonzero(self.watch[pairs[:,0]] | self.watch[pairs[:,1]]):
            a,b=pairs[j]
            i=self.indices.get(a)
            other=b
            if i is None:
                i=self.indices.get(b)
                other=a
            if i is None or self.born[i]<0 or self.hit_time[i]>=0:
                continue
            if self.referee.strike(d,self.team,other,self.prior_velocity[i],d.contact.pos[j]):
                self.hits+=1
                self.hit_time[i]=d.time

    def step(self,d,keys):
        for i in np.flatnonzero(self.born>=0):
            age=d.time-self.born[i]
            if age>=3. or (self.hit_time[i]>=0 and d.time-self.hit_time[i]>.15):
                self.park(d,int(i))
            elif age>.08:
                self.model.geom_conaffinity[self.geoms[i]]|=2|4
        if keys&FIRE:
            self.fire(d)

    def flags(self):
        return {BALL_WIRE_START+self.team*BALL_COUNT+i:int(t>=0) for i,t in enumerate(self.born)}
