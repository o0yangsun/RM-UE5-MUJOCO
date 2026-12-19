"""RMUC 2027 field mechanisms. Kinematic fixtures and releasable free bodies."""
import math
import random
import numpy as np
import mujoco as mj
from field_layout import ARM,FRAME,NORMAL,ORIGINS,PEG,TRAIN_CELL

def vec(a):
    return " ".join(map(str,a))

def cell_shell(k,n):
    along=np.array([1.,0.,0.])
    across=np.cross(n,along)
    collision='contype="16" conaffinity="31" friction="1 .006 .001"'
    shell=[]
    # CAD radii: the socket flange is about 41 mm, the ribbed waist 33 mm,
    # and the closed end flange 48 mm. Model these separately so the
    # gripper can actually fit around the middle of the energy unit.
    sections=(
        ("mouth",.030,.011,.010,-.059,.014),
        ("waist",.026,.0065,.0075,0.,.046),
    )
    for name,radius,radial_half,tangent_half,z,length_half in sections:
        for i in range(12):
            a=i*math.tau/12
            radial=math.cos(a)*along+math.sin(a)*across
            tangent=np.cross(n,radial)
            orientation=np.empty(4)
            mj.mju_mat2Quat(orientation,np.column_stack((radial,tangent,n)).ravel())
            shell.append(f'<geom name="cell{k}_{name}_{i}" type="box" pos="{vec(radius*radial+z*n)}" quat="{vec(orientation)}" size="{radial_half} {tangent_half} {length_half}" {collision}/>')
    shell.append(f'<geom name="cell{k}_cap" type="cylinder" fromto="{vec(.045*n)} {vec(.075*n)}" size=".046" {collision}/>')
    return "".join(shell)

def fixture_xml():
    parts=[]
    locks=[]
    stationary=[]
    for k,p in ORIGINS.items():
        geom=[]
        def box(center,size,yaw=0):
            geom.append(f'<geom type="box" pos="{vec(center)}" size="{vec(size)}" euler="0 0 {yaw}" contype="8" conaffinity="22"/>')
        if k==TRAIN_CELL:
            parts.append(f'<body name="part{k}" pos="{vec(p)}"><freejoint name="free{k}"/><inertial pos="0 0 0" mass=".4" diaginertia=".0009 .0009 .0009"/>{cell_shell(k,NORMAL[k])}</body>')
            locks.append(f'<weld name="train_park" body1="part{k}" anchor="{vec(p)}" solref=".009 1"/>')
            continue
        if k>=70:
            side=(k-70)%2
            n=FRAME[:,0]*(1-2*side)
            if k<72:
                box(-.025*n,[.02,.05,.055],-math.pi/4)
            else:
                box([0,0,0],[.012,.047,.047],-math.pi/4)
                geom.append(f'<geom name="assemblypin{side}" type="cylinder" fromto="{vec(.018*n)} {vec(PEG[side]-p)}" size=".0175" contype="8" conaffinity="22"/>')
        elif k==43:
            for i in range(5):
                a=i*math.tau/5
                for sign in (-1,1):
                    offset=FRAME@[sign*.30,.7*math.sin(a),.70*math.cos(a)]
                    geom.append(f'<geom type="sphere" size=".146" pos="{vec(offset)}" contype="8" conaffinity="22"/>')
        elif k<=45:
            for i in range(3):
                a=i*math.tau/3+(math.pi if k==44 else 0)
                box([.264*math.cos(a),.264*math.sin(a),[.10,0,-.10][i]],[.024,.07,.064],a)
        elif k<=51:
            n=NORMAL[k]
            box([0,0,0],[.078,.202,.292],math.atan2(n[1],n[0]))
        elif k<58:
            if (k-52)%3==0:
                box([0,0,0],[.064,.208,.258],-math.pi/4)
            else:
                q=ARM[(k-52)//3]
                i=(k-52)%3
                geom.append(f'<geom type="capsule" fromto="0 0 0 {vec(q[i]-q[i-1])}" size=".045" contype="8" conaffinity="22"/>')
        else:
            n=NORMAL[k]
            # The rack keeps its own pin. The energy unit is a hollow socket
            # with a ring-shaped collision proxy and a closed distal end.
            pin_ends=vec(p-.080*n)+" "+vec(p+.038*n)
            stationary.append(f'<geom name="rackpin{k}" type="cylinder" fromto="{pin_ends}" size=".0175" contype="8" conaffinity="22"/>')
            parts.append(f'<body name="part{k}" pos="{vec(p)}"><freejoint name="free{k}"/><inertial pos="0 0 0" mass=".4" diaginertia=".0009 .0009 .0009"/>{cell_shell(k,n)}</body>')
            locks.append(f'<weld name="lock{k}" body1="part{k}" anchor="{vec(p)}" solref=".009 1"/>')
            continue
        parts.append(f'<body name="part{k}" pos="{vec(p)}" mocap="true">{"".join(geom)}</body>')
    return '<mujoco><compiler angle="radian"/><worldbody>'+''.join(stationary+parts)+'</worldbody><equality>'+''.join(locks)+'</equality></mujoco>'

def smooth(x):
    a=min(1,max(0,x))
    return a*a*(3-2*a)

def quat(axis,a):
    return np.r_[math.cos(a/2),axis*math.sin(a/2)]

def align(a,b):
    # Shortest rotation between vectors. Neither linkage folds through 180 deg.
    q=np.r_[np.linalg.norm(a)*np.linalg.norm(b)+a@b,np.cross(a,b)]
    return q/np.linalg.norm(q)

CORE_HOME=np.zeros(6)
# Nominal difficulty poses from table 5-10, specified as a displacement from
# E=(-200,200,800) mm and yaw, elevation above horizontal, and roll in degrees.
CORE_LEVELS={
    1:np.array([.15,0.,-.12,0.,0.,0.]),
    2:np.array([.14,-.04,-.10,25.,25.,15.]),
    # The reference footage shows L3 moving to E≈(-112,160,641) mm
    # before reaching its final insertion pose. The final sampled posture
    # uses a modest tilt and roll, with E in the rulebook's allowed range.
    3:np.array([.115,-.04,-.12,-8.,12.,-10.]),
}
CORE_LIFT={1:0.,2:.15,3:.15}
CORE_RECOVERY=np.array([.02,0.,-.035,0.,-65.,0.])


def core_rotation(side,angles):
    sign=1-2*side
    basis=FRAME@np.diag([sign,sign,1.])
    yaw,pitch,roll=np.radians(angles)
    cy,sy=math.cos(yaw),math.sin(yaw)
    cp,sp=math.cos(pitch),math.sin(pitch)
    cr,sr=math.cos(roll),math.sin(roll)
    rz=np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])
    ry=np.array([[cp,0,-sp],[0,1,0],[sp,0,cp]])
    rx=np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
    return basis@rz@ry@rx@basis.T


def arm_pose(side,parameters):
    """Solve both fixed-length links from the target assembly-pin pose."""
    s,e,w,c=ARM[side]
    sign=1-2*side
    basis=FRAME@np.diag([sign,sign,1.])
    rotation=core_rotation(side,parameters[3:])
    rot=np.empty(4)
    mj.mju_mat2Quat(rot,rotation.ravel())
    goal=PEG[side]+basis@parameters[:3]-rotation@(PEG[side]-c)
    tip=goal+rotation@(w-c)
    L1,L2=np.linalg.norm(e-s),np.linalg.norm(w-e)
    axis=tip-s
    d=np.linalg.norm(axis)
    if not abs(L1-L2)<d<L1+L2:
        raise ValueError('core outside linkage workspace')
    u=axis/d
    t=(L1**2-L2**2+d*d)/(2*d)
    elbow_dir=e-s-u*((e-s)@u)
    joint=s+t*u+math.sqrt(L1**2-t*t)*elbow_dir/np.linalg.norm(elbow_dir)
    return [(goal,rot),(s,align(e-s,joint-s)),(joint,align(w-e,tip-joint))]

class Field:
    CORE,RUNE,BASE,STOP,TEAM,RELEASE,START=256,512,1024,2048,4096,8192,16384
    def __init__(self,m,d):
        self.model=m
        self.mocap={k:m.body(f"field/part{k}").mocapid[0] for k in (*range(43,58),*range(70,74))}
        self.locks=[m.equality(f"field/lock{k}").id for k in range(58,70)]
        self.cell_bodies=[m.body(f"field/part{k}").id for k in range(58,70)]
        self.cell_geoms={g:slot for slot,b in enumerate(self.cell_bodies)
                         for g in range(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b])}
        self.cell_axes=np.array([NORMAL[k] for k in range(58,70)])
        self.contact_wrench=np.zeros(6)
        self.demo_pulls={}
        self.base=[0.,0.]
        self.open=[False,False]
        self.stop=[False,False]
        self.post=[0.,0.]
        self.side=0
        self.angle=0.
        self.active=-100.
        self.sign=random.choice([-1,1])
        self.direction=random.choice([-1,1])
        self.a,self.omega=.85,1.93
        self.extension=[0.,0.]
        self.target=[False,False]
        self.level=[1,1]
        self.phase=[0,0]
        self.pose=[CORE_HOME.copy(),CORE_HOME.copy()]
        self.from_pose=[CORE_HOME.copy(),CORE_HOME.copy()]
        self.to_pose=[CORE_HOME.copy(),CORE_HOME.copy()]
        self.motion=[1.,1.]
        self.slide_pose=[np.zeros(3),np.zeros(3)]
        self.slide_from=[np.zeros(3),np.zeros(3)]
        self.slide_to=[np.zeros(3),np.zeros(3)]
        self.slide_motion=[1.,1.]
        self.prev=0
        self.time=d.time
        self.started=None
        self.left=420
        self.count=[6,6]
        self.moving=False
        self.step(d,0)

    def command_core(self,side,target):
        self.from_pose[side]=self.pose[side].copy()
        self.to_pose[side]=target.copy()
        self.motion[side]=0.

    def command_slide(self,side,target):
        self.slide_from[side]=self.slide_pose[side].copy()
        self.slide_to[side]=np.asarray(target,dtype=float)
        self.slide_motion[side]=0.

    def release_cell(self,d,slot,demonstration=False):
        if not d.eq_active[self.locks[slot]]:
            return
        d.eq_active[self.locks[slot]]=0
        self.count[slot//6]-=1
        if demonstration:
            v=self.model.joint(f"field/free{58+slot}").dofadr[0]
            d.qvel[v:v+3]=.45*self.cell_axes[slot]
            self.demo_pulls[slot]=d.time

    def update_demo_pulls(self,d):
        # Pull along the actual pin until the hollow socket is clear, then
        # release toward the playing area. This leaves the rack pin in place.
        for slot,start in list(self.demo_pulls.items()):
            body=self.cell_bodies[slot]
            axis=self.cell_axes[slot]
            travel=(d.xpos[body]-ORIGINS[58+slot])@axis
            if travel>=.125 or d.time-start>.28:
                d.xfrc_applied[body,:3]=0.
                velocity=self.model.joint(f"field/free{58+slot}").dofadr[0]
                d.qvel[velocity:velocity+3]+=np.array([-.65 if slot<6 else .65,0,0])
                del self.demo_pulls[slot]
            else:
                d.xfrc_applied[body,:3]=12.*axis-np.array([0,0,-.4*9.81])

    def check_cell_pulls(self,d):
        # Approximate the magnetic retention by a 10 N outward breakaway force.
        # Gravity and the fixture's own contacts must not trigger removal.
        pull=np.einsum("ij,ij->i",d.xfrc_applied[self.cell_bodies,:3],self.cell_axes)
        for index,(a,b) in enumerate(d.contact.geom):
            slot=self.cell_geoms.get(a)
            if slot is None:
                slot=self.cell_geoms.get(b)
                other,sign=a,1
            else:
                other,sign=b,-1
            if slot is None or not d.eq_active[self.locks[slot]]:
                continue
            if not self.model.geom_contype[other] & 6:
                continue
            mj.mj_contactForce(self.model,d,index,self.contact_wrench)
            axis=d.contact.frame[index].reshape(3,3)@self.cell_axes[slot]
            pull[slot]+=sign*float(axis@self.contact_wrench[:3])
        for slot in np.flatnonzero(pull>10.):
            self.release_cell(d,int(slot))

    def step(self,d,keys):
        down=keys&~self.prev
        self.prev=keys
        now=d.time
        dt=max(0.,now-self.time)
        self.time=now
        if self.started is None and keys & (63|self.CORE|self.RUNE|self.BASE|self.STOP|self.START|self.RELEASE):
            self.started=now
        t=0 if self.started is None else min(420.,now-self.started)
        self.left=math.ceil(420.-t)
        if down & self.TEAM:
            self.side=1-self.side
        j=self.side
        if down & self.BASE:
            self.open[j]=True
            self.stop[1-j]=True
        if down & self.STOP:
            self.stop[j]=True
        if down & self.CORE:
            if keys & 32768:
                self.level[j]=self.level[j]%3+1
                self.target[j]=True
            else:
                self.target[j]=not self.target[j]
            self.phase[j]=0
            self.command_slide(j,[0,0,0])
            self.command_core(j,CORE_LEVELS[self.level[j]] if self.target[j] else CORE_HOME)
        if down & self.RUNE and t>=180 and t-self.active>=20:
            self.active=t
            self.a=random.uniform(.780,1.045)
            self.omega=random.uniform(1.884,2.)
        if down & self.RELEASE and keys & 32768 and self.target[j]:
            # Manual demonstration of the video sequence after 100 mm
            # insertion: lift, P flip, Q alignment, recovery, home.
            limit={1:0,2:1,3:3}[self.level[j]]
            self.phase[j]+=1
            phase=self.phase[j]
            if phase<=limit:
                self.command_slide(j,[CORE_LIFT[self.level[j]],90. if phase>=2 else 0.,30. if phase>=3 else 0.])
            elif phase==limit+1:
                self.command_slide(j,[0,0,0])
                self.command_core(j,CORE_RECOVERY)
            else:
                self.phase[j]=0
                self.target[j]=False
                self.command_core(j,CORE_HOME)
        elif down & self.RELEASE and not keys & 32768 and self.count[j]:
            slot=next(i for i in range(6*j,6*j+6) if d.eq_active[self.locks[i]])
            self.release_cell(d,slot,demonstration=True)
        self.check_cell_pulls(d)
        self.update_demo_pulls(d)
        self.moving=t-self.active<20
        speed=(self.a*math.sin(self.omega*(t-self.active))+2.09-self.a if self.moving else math.pi/3)
        if self.started is not None and self.left:
            self.angle+=self.sign*speed*dt
        d.mocap_quat[self.mocap[43]]=[math.cos(self.angle/2),math.sin(self.angle/2)*.70710678,-math.sin(self.angle/2)*.70710678,0.]
        for side in (0,1):
            if t>=180:
                self.stop[side]=True
            if self.stop[side]:
                delta=math.remainder(-self.post[side],math.tau)
                self.post[side]+=min(dt*2.51,max(-dt*2.51,delta))
            else:
                self.post[side]+=self.direction*dt*.8*math.pi*min(1,t/5)
            a=self.post[side]*.5
            d.mocap_quat[self.mocap[44+side]]=[math.cos(a),0.,0.,math.sin(a)]
            if self.open[side] and self.base[side]<1:
                self.base[side]=min(1,self.base[side]+dt/1.5)
                for k in range(46+3*side,49+3*side):
                    d.mocap_pos[self.mocap[k]]=ORIGINS[k]+NORMAL[k]*(.165*smooth(self.base[side]))
            old=self.motion[side]
            progress=min(1.,old+dt/2.5)
            self.motion[side]=progress
            weight=smooth(progress)
            self.extension[side]=weight if self.target[side] else (1.-weight if old<1. else 0.)
            if progress!=old:
                self.pose[side]=self.from_pose[side]+weight*(self.to_pose[side]-self.from_pose[side])
                for i,(pos,q) in enumerate(arm_pose(side,self.pose[side])):
                    slot=self.mocap[52+side*3+i]
                    d.mocap_pos[slot]=pos
                    d.mocap_quat[slot]=q
            slide_old=self.slide_motion[side]
            slide_progress=min(1.,slide_old+dt/1.2)
            self.slide_motion[side]=slide_progress
            if slide_old!=slide_progress:
                self.slide_pose[side]=self.slide_from[side]+smooth(slide_progress)*(self.slide_to[side]-self.slide_from[side])
            if progress!=old or slide_progress!=slide_old:
                body_rotation=core_rotation(side,self.pose[side][3:])
                lift,p_flip,q_turn=self.slide_pose[side]
                center=d.mocap_pos[self.mocap[52+side*3]]
                pivot=center+body_rotation@(ORIGINS[70+side]-ORIGINS[52+side*3]+np.array([0,0,lift]))
                # Q is fixed to the face disk. After P flips the pin upward,
                # Q sweeps that tilted pin around the disk normal.
                pivot_rotation=body_rotation@core_rotation(side,[0,0,q_turn])@core_rotation(side,[0,p_flip,0])
                for k,rotation in ((70+side,body_rotation),(72+side,pivot_rotation)):
                    d.mocap_pos[self.mocap[k]]=pivot
                    q=np.empty(4)
                    mj.mju_mat2Quat(q,rotation.ravel())
                    d.mocap_quat[self.mocap[k]]=q

    def status(self):
        j=self.side
        return (1 | j<<1 | int(self.base[j]>=1.)<<2 | int(self.stop[j])<<3 |
                int(self.target[j])<<4 | int(self.moving)<<5 | self.count[j]<<6 |
                int(self.left<=240)<<9 | int(self.open[j] and self.base[j]<1.)<<11 |
                self.level[j]<<14)
