"""RMUC 2027 field mechanisms. Kinematic fixtures and releasable free bodies."""
import math
import random
import numpy as np
import mujoco as mj
from field_layout import ARM,FRAME,NORMAL,ORIGINS,PEG,TRAIN_CELL

CELL_IDS=(*range(58,70),TRAIN_CELL)
SOCKET_MOUTH=-.073
INSERT_DEPTH=.095             # nominal 100 mm, allowing for CAD lip and clearance
PIN_RADIUS=.0175
Q_GOAL=math.radians(30)
PIN_CONTACT_BITS=(32,64)
CELL_CONTACTS=31|PIN_CONTACT_BITS[0]|PIN_CONTACT_BITS[1]

def vec(a):
    return " ".join(map(str,a))

def cell_shell(k,n):
    along=np.array([1.,0.,0.])
    across=np.cross(n,along)
    collision=f'contype="16" conaffinity="{CELL_CONTACTS}" friction="1 .006 .001"'
    shell=[]
    # CAD radii: the socket flange is about 41 mm, the ribbed waist 33 mm,
    # and the closed end flange 48 mm. Model these separately so the
    # gripper can actually fit around the middle of the energy unit.
    sections=(
        # 8 mm lead-in, inner radius 31 -> 27 mm. The two shorter
        # rings approximate a chamfer without filling the socket bore.
        ("lip",.036,.005,.010,-.071,.002),
        ("lead",.035,.006,.0095,-.067,.002),
        ("mouth",.034,.007,.009,-.055,.010),
        ("waist",.030,.004,.0085,0.,.046),
    )
    for name,radius,radial_half,tangent_half,z,length_half in sections:
        for i in range(12):
            a=i*math.tau/12
            radial=math.cos(a)*along+math.sin(a)*across
            tangent=np.cross(n,radial)
            orientation=np.empty(4)
            mj.mju_mat2Quat(orientation,np.column_stack((radial,tangent,n)).ravel())
            shell.append(f'<geom name="cell{k}_{name}_{i}" type="box" pos="{vec(radius*radial+z*n)}" quat="{vec(orientation)}" size="{radial_half} {tangent_half} {length_half}" {collision}/>')
    # Smooth end cap slides across the pad on opening. The rubber pad
    # material still dominates contact on the textured central waist.
    cap=f'contype="16" conaffinity="{CELL_CONTACTS}" friction=".35 .002 .0001" priority="7" solref=".007 1"'
    shell.append(f'<geom name="cell{k}_cap" type="cylinder" fromto="{vec(.045*n)} {vec(.075*n)}" size=".046" {cap}/>')
    return "".join(shell)


def core_mechanics(side):
    """Three physical axes under the moving core: slide, Q disk, P pin."""
    k=70+side
    n=FRAME[:,0]*(1-2*side)
    p_axis=-FRAME[:,1]*(1-2*side)
    offset=ORIGINS[k]-ORIGINS[52+3*side]
    tip=PEG[side]-ORIGINS[k]
    contact=PIN_CONTACT_BITS[side]
    return f'''<body name="part{k}" pos="{vec(offset)}" gravcomp="1">
      <joint name="slide{side}" type="slide" axis="0 0 1" range="0 .15" limited="true" damping="4" armature=".01"/>
      <inertial pos="0 0 0" mass=".65" diaginertia=".003 .003 .003"/>
      <geom type="box" pos="{vec(-.025*n)}" size=".02 .05 .055" euler="0 0 {-math.pi/4}" contype="{contact}" conaffinity="6"/>
      <body name="disk{side}" gravcomp="1">
        <joint name="rotateq{side}" type="hinge" axis="{vec(n)}" range="{-math.pi/2} {math.pi/2}" limited="true" damping=".025" armature=".001"/>
        <inertial pos="0 0 0" mass=".25" diaginertia=".002 .002 .002"/>
        <body name="part{72+side}" gravcomp="1">
          <joint name="rotatep{side}" type="hinge" axis="{vec(p_axis)}" range="0 {math.pi/2}" limited="true" damping=".06" armature=".001"/>
          <inertial pos="{vec(.04*n)}" mass=".35" diaginertia=".0015 .0015 .0015"/>
          <geom type="box" size=".012 .047 .047" euler="0 0 {-math.pi/4}" contype="{contact}" conaffinity="6"/>
          <geom name="assemblypin{side}" type="cylinder" fromto="{vec(.012*n)} {vec(tip-.010*n)}" size="{PIN_RADIUS}" contype="{contact}" conaffinity="6" friction=".35 .006 .001"/>
          <geom name="assemblytip{side}" type="sphere" pos="{vec(tip-.014*n)}" size=".014" contype="{contact}" conaffinity="6" friction=".35 .006 .001"/>
        </body>
      </body>
    </body>'''

def fixture_xml():
    parts=[]
    locks=[]
    stationary=[]
    for k,p in ORIGINS.items():
        geom=[]
        def box(center,size,yaw=0,name=""):
            attribute=f' name="{name}"' if name else ""
            geom.append(f'<geom{attribute} type="box" pos="{vec(center)}" size="{vec(size)}" euler="0 0 {yaw}" contype="8" conaffinity="22"/>')
        if k==TRAIN_CELL:
            parts.append(f'<body name="part{k}" pos="{vec(p)}"><freejoint name="free{k}"/><inertial pos="0 0 0" mass=".4" diaginertia=".0009 .0009 .0009"/>{cell_shell(k,NORMAL[k])}</body>')
            locks.append(f'<weld name="train_park" body1="part{k}" anchor="{vec(p)}" solref=".009 1"/>')
            continue
        if k>=70:
            continue
        elif k==43:
            for i in range(5):
                a=i*math.tau/5
                for sign in (-1,1):
                    offset=FRAME@[sign*.30,.7*math.sin(a),.70*math.cos(a)]
                    geom.append(f'<geom type="sphere" size=".146" pos="{vec(offset)}" contype="8" conaffinity="22"/>')
        elif k<=45:
            for i in range(3):
                a=i*math.tau/3+(math.pi if k==44 else 0)
                box([.264*math.cos(a),.264*math.sin(a),[.10,0,-.10][i]],[.024,.07,.064],a,f"postarmor{k-44}_{i}")
        elif k<=51:
            n=NORMAL[k]
            box([0,0,0],[.078,.202,.292],math.atan2(n[1],n[0]))
        elif k<58:
            if (k-52)%3==0:
                # The face is open around the carriage track. A solid box
                # across the slot would obstruct the inserted cell as P flips.
                sign=1-2*((k-52)//3)
                n=FRAME[:,0]*sign
                lateral=FRAME[:,1]*sign
                for edge in (-1,1):
                    box(edge*.167*lateral,[.064,.041,.258],-math.pi/4)
                box(-.035*n,[.035,.126,.258],-math.pi/4)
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
        mechanism=core_mechanics((k-52)//3) if k in (52,55) else ""
        parts.append(f'<body name="part{k}" pos="{vec(p)}" mocap="true">{"".join(geom)}{mechanism}</body>')
    for k in CELL_IDS:
        for side in range(2):
            locks.append(f'<weld name="mount{side}_{k}" body1="part{72+side}" body2="part{k}" active="false" solref=".012 1"/>')
        if k!=TRAIN_CELL:
            locks.append(f'<weld name="spent{k}" body1="part{k}" active="false" solref=".009 1"/>')
    for side in range(2):
        sign=1-2*side
        for i in range(3):
            angle=(-2*math.pi*i/3)+(math.pi if side==0 else 0.)
            n=np.array([math.cos(angle),math.sin(angle),0.])
            for j,z in enumerate((.66,.82)):
                pos=np.array([11.624*sign,0,z])+.19*n
                stationary.append(f'<geom name="basearmor{side}_{2*i+j}" type="box" pos="{vec(pos)}" size=".0055 .073 .0725" euler="0 0 {angle}" contype="256" conaffinity="128" solref=".006 .8"/>')
        for name in ("slide","rotatep","rotateq"):
            locks.append(f'<joint name="hold_{name}{side}" joint1="{name}{side}" polycoef="0 0 0 0 0" solref=".008 1"/>')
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
    # Within the rulebook's allowed E range. Raise and advance the socket
    # slightly so the wrist/camera can clear the real high-ground lip.
    3:np.array([.19,-.04,-.10,-8.,12.,-10.]),
}
# The paired posture leaves space for the adjacent face while retaining
# the same rulebook coordinate range as level three.
CORE_LEVELS[4]=np.array([.19,-.08,-.10,-8.,0.,-10.])
CORE_LIFT={1:0.,2:.15,3:.15,4:.15}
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


def paired_core_pose(owner):
    other=1-owner
    basis=FRAME@np.diag([1-2*owner,1-2*owner,1])
    reverse=FRAME@np.diag([2*owner-1,2*owner-1,1])
    tip=PEG[owner]+basis@CORE_LEVELS[4][:3]
    other_tip=tip+basis@np.array([0.,-.40,0.])
    yaw,pitch,roll=CORE_LEVELS[4][3:]
    return np.r_[reverse.T@(other_tip-PEG[other]),[180.+yaw,-pitch,-roll]]

class Field:
    CORE,RUNE,BASE,STOP,TEAM,RELEASE,START=256,512,1024,2048,4096,8192,16384
    CONFIRM=1<<17
    IDLE,READY,INSERTED,LIFTED,FLIPPED,ALIGNED,RECOVERING,SUCCESS,FAILED=range(9)
    def __init__(self,m,d,competition=False):
        self.model=m
        self.competition=competition
        self.mocap={k:m.body(f"field/part{k}").mocapid[0] for k in range(43,58)}
        self.locks=[m.equality(f"field/lock{k}").id for k in range(58,70)]
        self.cell_bodies=[m.body(f"field/part{k}").id for k in range(58,70)]
        self.cell_geoms={g:slot for slot,b in enumerate(self.cell_bodies)
                         for g in range(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b])}
        self.cell_axes=np.array([NORMAL[k] for k in range(58,70)])
        self.cells={k:m.body(f"field/part{k}").id for k in CELL_IDS}
        self.mounts=[{k:m.equality(f"field/mount{s}_{k}").id for k in CELL_IDS} for s in range(2)]
        self.pins=[m.body(f"field/part{72+s}").id for s in range(2)]
        self.axes=[[m.joint(f"field/{name}{s}") for name in ("slide","rotatep","rotateq")] for s in range(2)]
        self.axis_q=[[j.qposadr[0] for j in row] for row in self.axes]
        self.axis_v=[[j.dofadr[0] for j in row] for row in self.axes]
        self.axis_hold=[[m.equality(f"field/hold_{name}{s}").id for name in ("slide","rotatep","rotateq")] for s in range(2)]
        self.mounted=[None,None]
        self.stage=[self.IDLE,self.IDLE]
        self.depth=[0.,0.]
        self.radial_error=[-1.,-1.]
        self.angle_error=[0.,0.]
        self.completed=[0,0]
        self.completed_levels=[set(),set()]
        self.events=[]
        self.sync_owner=None
        self.sync_deadline=None
        self.sync_confirmed=[False,False]
        self.sync_step_times=[{},{}]
        self.sync_failed=False
        self.sync_recovering=False
        self.abort_at=[None,None]
        self.q_goal=[Q_GOAL,Q_GOAL]
        self.eligible=[set(),set()]
        self.seat_time=[None,None]
        self.align_time=[None,None]
        self.pull_time=[None,None]
        self.failed_until=[0.,0.]
        self.confirm_block_until=[0.,0.]
        self.consumed=set()
        for k,b in self.cells.items():
            geoms=slice(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b])
            m.geom_contype[geoms]=16
            m.geom_conaffinity[geoms]=CELL_CONTACTS
        self.contact_wrench=np.zeros(6)
        self.demo_pulls={}
        self.base=[0.,0.]
        self.open=[False,False]
        self.stop=[False,False]
        self.post=[0.,0.]
        self.side=1 if self.competition else 0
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

    def is_attached(self,k):
        return k in self.mounted

    def available_level(self,side):
        if not self.competition:
            return 4 if 4 not in self.completed_levels[side] else 3
        elapsed=420-self.left
        unlocked=1
        while unlocked<min(4,1+elapsed//60) and unlocked in self.completed_levels[side]:
            unlocked+=1
        return min(unlocked,3) if 4 in self.completed_levels[side] else unlocked

    def lift_distance(self,level):
        return .10 if self.competition and level>=2 else CORE_LIFT[level]

    def begin_sync(self,side):
        other=1-side
        if self.target[other] or self.motion[other]<1 or self.mounted[other] is not None or 4 in self.completed_levels[side]:
            return False
        self.sync_owner=side
        self.sync_deadline=None
        self.sync_confirmed=[False,False]
        self.sync_step_times=[{},{}]
        self.sync_failed=False
        self.sync_recovering=False
        pair=paired_core_pose(side)
        for j,pose in ((side,CORE_LEVELS[4]),(other,pair)):
            self.level[j]=4
            self.target[j]=True
            self.stage[j]=self.IDLE
            self.phase[j]=0
            self.depth[j]=0.
            self.eligible[j].clear()
            self.q_goal[j]=math.radians(random.choice((-30,30)))
            self.command_slide(j,[0,0,0])
            self.command_core(j,pose)
        return True

    def record_completion(self,side,level):
        self.completed[side]+=1
        self.completed_levels[side].add(level)
        self.events.append((side,level))

    def recover(self,d,side):
        self.stage[side]=self.RECOVERING
        self.slide_pose[side]=d.qpos[self.axis_q[side]]*[1.,180/math.pi,180/math.pi]
        self.command_slide(side,[0,0,0])
        self.command_core(side,CORE_RECOVERY)

    def assembly_valid(self,d,side):
        k=self.mounted[side]
        if k is None:
            return False
        depth,radial,entry,cosine=self.insertion(d,side,k)
        lift,p,q=d.qpos[self.axis_q[side]]
        level=self.level[side]
        required=(self.INSERTED,self.LIFTED,self.ALIGNED,self.ALIGNED)[level-1]
        return (self.stage[side]>=required and self.stage[side]<=self.ALIGNED and
                depth>=INSERT_DEPTH-.004 and radial<.007 and entry<.007 and cosine>.99 and
                (level==1 or lift>=self.lift_distance(level)-.005) and
                (level<3 or p>=math.radians(87) and abs(q-self.q_goal[side])<math.radians(2.5)))

    def update_sync(self,d):
        if self.sync_owner is None:
            return
        if self.sync_recovering:
            if all(not target for target in self.target) and all(v>=1 for v in self.motion):
                self.sync_owner=None
                self.sync_deadline=None
                self.sync_confirmed=[False,False]
                self.sync_step_times=[{},{}]
                self.sync_recovering=False
                self.level=[3,3]
                self.q_goal=[Q_GOAL,Q_GOAL]
                if self.competition:
                    self.side=1
            return
        if self.sync_deadline is None and all(v>=1 for v in self.motion):
            self.sync_deadline=d.time+45.
        if self.sync_deadline is None:
            return
        # Rulebook p.88: both halves must finish steps 2, 3, 5 and 6
        # within five seconds of each other. P flip alone has no such window.
        for side in range(2):
            stage=self.stage[side]
            if self.INSERTED<=stage<=self.ALIGNED:
                for step,threshold in ((2,self.INSERTED),(3,self.LIFTED),(5,self.ALIGNED)):
                    if stage>=threshold:
                        self.sync_step_times[side].setdefault(step,d.time)
            if self.sync_confirmed[side]:
                self.sync_step_times[side].setdefault(6,d.time)
        expired=d.time>=self.sync_deadline
        for step in (2,3,5,6):
            times=[self.sync_step_times[j].get(step) for j in range(2)]
            if all(t is not None for t in times):
                expired|=abs(times[0]-times[1])>5.
            elif any(t is not None for t in times):
                expired|=d.time-next(t for t in times if t is not None)>5.
        if all(self.sync_confirmed) and not all(self.assembly_valid(d,j) for j in range(2)):
            expired=True
        if expired:
            self.sync_failed=True
            for side in range(2):
                self.recover(d,side)
            self.sync_recovering=True
        elif all(self.sync_confirmed):
            self.record_completion(self.sync_owner,4)
            for side in range(2):
                self.recover(d,side)
            self.sync_recovering=True

    def insertion(self,d,side,k):
        """Depth and radial errors at the actual socket opening and pin tip."""
        pin=self.pins[side]
        body=self.cells[k]
        R=d.xmat[pin].reshape(3,3)
        vector=R@(PEG[side]-ORIGINS[70+side])
        n=vector/np.linalg.norm(vector)
        tip=d.xpos[pin]+vector
        axis=d.xmat[body].reshape(3,3)@NORMAL[k]
        mouth=d.xpos[body]+SOCKET_MOUTH*axis
        delta=tip-mouth
        depth=float(delta@axis)
        radial=float(np.linalg.norm(delta-depth*axis))
        entry=tip-n*depth-mouth
        entry_error=float(np.linalg.norm(entry-(entry@axis)*axis))
        return depth,radial,entry_error,float(axis@n)

    def attach_cell(self,d,side,k):
        body,pin=self.cells[k],self.pins[side]
        e=self.mounts[side][k]
        rel=d.xmat[pin].reshape(3,3).T@(d.xpos[body]-d.xpos[pin])
        inverse=np.empty(4); quaternion=np.empty(4)
        mj.mju_negQuat(inverse,d.xquat[pin])
        mj.mju_mulQuat(quaternion,inverse,d.xquat[body])
        self.model.eq_data[e,3:10]=np.r_[rel,quaternion]
        d.eq_active[e]=1
        # The seated parts are now one mechanically retained assembly.
        # Avoid solver forces between its own socket and pin while retaining
        # collisions with all other field, robot and cell geometry.
        geoms=slice(self.model.body_geomadr[body],self.model.body_geomadr[body]+self.model.body_geomnum[body])
        self.model.geom_conaffinity[geoms]&=~PIN_CONTACT_BITS[side]
        self.mounted[side]=k
        self.stage[side]=self.INSERTED
        self.seat_time[side]=d.time
        self.align_time[side]=None
        self.pull_time[side]=None

    def consume_cell(self,d,side):
        k=self.mounted[side]
        if k is None:
            return
        d.eq_active[self.mounts[side][k]]=0
        joint=self.model.joint(f"field/free{k}")
        q,v=joint.qposadr[0],joint.dofadr[0]
        park=ORIGINS[TRAIN_CELL]+np.array([0.,0.,0. if k==TRAIN_CELL else 1.+k])
        d.qpos[q:q+7]=np.r_[park,[1.,0.,0.,0.]]
        d.qvel[v:v+6]=0.
        b=self.cells[k]
        geoms=slice(self.model.body_geomadr[b],self.model.body_geomadr[b]+self.model.body_geomnum[b])
        self.model.geom_conaffinity[geoms]|=PIN_CONTACT_BITS[side]
        d.xfrc_applied[b]=0.
        if k==TRAIN_CELL:
            d.eq_active[self.model.equality("field/train_park").id]=1
        else:
            e=self.model.equality(f"field/spent{k}").id
            # World weld; its body-to-world relative transform is the inverse
            # of the parked free body's pose.
            self.model.eq_data[e,3:10]=np.r_[-park,[1.,0.,0.,0.]]
            d.eq_active[e]=1
            self.consumed.add(k)
        self.mounted[side]=None

    def mount_force(self,d,side,k):
        mask=(d.efc_type==mj.mjtConstraint.mjCNSTR_EQUALITY)&(d.efc_id==self.mounts[side][k])
        if not np.any(mask):
            return 0.
        force=np.zeros(self.model.nv)
        mj.mj_mulJacTVec(self.model,d,force,np.where(mask,d.efc_force,0.))
        joint=self.model.joint(f"field/free{k}")
        axis=d.xmat[self.cells[k]].reshape(3,3)@NORMAL[k]
        return -float(force[joint.dofadr[0]:joint.dofadr[0]+3]@axis)

    def update_assembly(self,d,side,confirm,grip_open):
        confirm=confirm and d.time>=self.confirm_block_until[side]
        stage=self.stage[side]
        k=self.mounted[side]
        if stage==self.RECOVERING:
            if self.motion[side]>=1 and self.slide_motion[side]>=1 and np.max(np.abs(d.qpos[self.axis_q[side]]))<.015:
                self.consume_cell(d,side)
                self.target[side]=False
                self.command_core(side,CORE_HOME)
                self.stage[side]=self.SUCCESS
            return
        if k is None:
            if confirm and self.target[side]:
                self.confirm_block_until[side]=d.time+1.
            if not self.target[side] or self.motion[side]<1 or self.slide_motion[side]<1 or self.phase[side]:
                self.eligible[side].clear()
                return
            if stage==self.FAILED and d.time<self.failed_until[side]:
                return
            self.stage[side]=self.READY
            self.depth[side]=0.
            self.radial_error[side]=-1.
            nearest=.35
            for k,b in self.cells.items():
                if k in self.consumed or self.is_attached(k):
                    continue
                if k!=TRAIN_CELL and d.eq_active[self.locks[k-58]]:
                    continue
                if k==TRAIN_CELL and d.eq_active[self.model.equality("field/train_park").id]:
                    continue
                distance=np.linalg.norm(d.xpos[b]-d.xpos[self.pins[side]])
                if distance>.35:
                    self.eligible[side].add(k)
                    continue
                depth,radial,entry,cosine=self.insertion(d,side,k)
                if distance<nearest:
                    nearest=distance
                    self.radial_error[side]=max(radial,entry)*1000
                    self.angle_error[side]=math.degrees(math.acos(np.clip(cosine,-1.,1.)))
                if depth<.025 or radial>.045 or cosine<.9:
                    self.eligible[side].add(k)
                if cosine>.95 and radial<.035 and entry<.035:
                    self.depth[side]=max(self.depth[side],depth)
                if k in self.eligible[side] and INSERT_DEPTH<=depth<=.118 and radial<.006 and entry<.006 and cosine>math.cos(math.radians(7)):
                    self.attach_cell(d,side,k)
                    break
            return
        depth,radial,entry,cosine=self.insertion(d,side,k)
        self.depth[side]=max(0.,depth)
        self.radial_error[side]=max(radial,entry)*1000
        self.angle_error[side]=math.degrees(math.acos(np.clip(cosine,-1.,1.)))
        # The magnetic seat retains the cell until an actual axial extraction
        # load is sustained. Do not trigger it on the first constraint solve.
        if d.time-self.seat_time[side]>.15 and self.mount_force(d,side,k)>10.:
            if self.pull_time[side] is None:
                self.pull_time[side]=d.time
        else:
            self.pull_time[side]=None
        if depth<.065 or radial>.02 or cosine<.9 or (self.pull_time[side] is not None and d.time-self.pull_time[side]>.08):
            print(f"[exchange] side={side} cell={k} released depth={depth:.3f} radial={radial:.3f} alignment={cosine:.3f} pull={self.mount_force(d,side,k):.1f}N",flush=True)
            d.eq_active[self.mounts[side][k]]=0
            body=self.cells[k]
            geoms=slice(self.model.body_geomadr[body],self.model.body_geomadr[body]+self.model.body_geomnum[body])
            self.model.geom_conaffinity[geoms]|=PIN_CONTACT_BITS[side]
            self.mounted[side]=None
            self.sync_confirmed[side]=False
            if self.sync_owner is not None:
                self.sync_deadline=d.time
            self.stage[side]=self.FAILED
            self.failed_until[side]=d.time+.6
            self.eligible[side].clear()
            self.slide_pose[side]=d.qpos[self.axis_q[side]]*[1.,180/math.pi,180/math.pi]
            self.command_slide(side,[0,0,0])
            return
        lift,p,q=d.qpos[self.axis_q[side]]
        level=self.level[side]
        if level>=2 and lift>=self.lift_distance(level)-.004:
            self.stage[side]=max(self.stage[side],self.LIFTED)
        if level>=3 and self.stage[side]>=self.LIFTED and p>=math.radians(88):
            self.stage[side]=max(self.stage[side],self.FLIPPED)
        if level>=3 and self.stage[side]>=self.FLIPPED:
            if abs(q-self.q_goal[side])<math.radians(2.5):
                if self.align_time[side] is None:
                    self.align_time[side]=d.time
                if d.time-self.align_time[side]>=.4:
                    self.stage[side]=self.ALIGNED
            else:
                self.align_time[side]=None
                self.stage[side]=self.FLIPPED
        # Confirm only from the measured pose, with an open gripper so the
        # fixture can recover without dragging the arm.
        if confirm and grip_open and self.assembly_valid(d,side):
            if level==4:
                if self.sync_deadline is not None and d.time<self.sync_deadline:
                    self.sync_confirmed[side]=True
            else:
                self.record_completion(side,level)
                self.recover(d,side)
        elif confirm:
            self.confirm_block_until[side]=d.time+1.

    def drive_mechanism(self,d,side):
        q=d.qpos[self.axis_q[side]]
        velocity=d.qvel[self.axis_v[side]]
        target=self.slide_pose[side]*[1.,math.pi/180,math.pi/180]
        locked=np.ones(3,dtype=bool)
        forces=np.zeros(3)
        stage=self.stage[side]
        if self.mounted[side] is not None and stage!=self.RECOVERING:
            level=self.level[side]
            target=np.array([self.lift_distance(level) if stage>=self.LIFTED else 0.,math.pi/2 if stage>=self.FLIPPED else 0.,self.q_goal[side] if stage==self.ALIGNED else 0.])
            if level>=2 and stage==self.INSERTED:
                locked[0]=False
                forces[0]=-4.-4.*velocity[0]
            if level>=3 and stage==self.LIFTED:
                locked[1]=False
                forces[1]=-.08*velocity[1]
            if level>=3 and stage>=self.FLIPPED and not self.sync_confirmed[side] and not (self.align_time[side] is not None and d.time-self.align_time[side]>=2.):
                locked[2]=False
                forces[2]=-.3*np.clip(q[2]/Q_GOAL,-1,1)-.03*velocity[2]
        for i,e in enumerate(self.axis_hold[side]):
            self.model.eq_data[e,0]=target[i]
            d.eq_active[e]=locked[i]
        d.qfrc_applied[self.axis_v[side]]=forces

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
        if self.started is None and keys & (63|self.CORE|self.RUNE|self.BASE|self.STOP|self.START|self.RELEASE|(1<<18)):
            self.started=now
        t=0 if self.started is None else min(420.,now-self.started)
        self.left=math.ceil(420.-t)
        if down & self.TEAM and (not self.competition or self.sync_owner is not None):
            self.side=1-self.side
        j=self.side
        if down & self.BASE and not self.competition:
            self.open[j]=True
            self.stop[1-j]=True
        if down & self.STOP and not self.competition:
            self.stop[j]=True
        if down & self.CORE and self.mounted[j] is None and self.sync_owner is None:
            if keys & 32768:
                self.level[j]=self.level[j]%self.available_level(j)+1
                self.target[j]=True
            else:
                self.target[j]=not self.target[j]
            self.phase[j]=0
            self.stage[j]=self.IDLE
            self.depth[j]=0.
            self.eligible[j].clear()
            if self.level[j]==4 and self.target[j]:
                if not self.begin_sync(j):
                    self.level[j]=3
                    self.target[j]=False
                    self.command_core(j,CORE_HOME)
            else:
                self.command_slide(j,[0,0,0])
                self.command_core(j,CORE_LEVELS[self.level[j]] if self.target[j] else CORE_HOME)
        if down & self.RUNE and t>=180 and t-self.active>=20:
            self.active=t
            self.a=random.uniform(.780,1.045)
            self.omega=random.uniform(1.884,2.)
        if down & self.RELEASE and keys & 32768 and self.target[j] and self.mounted[j] is None and self.sync_owner is None:
            # Manual demonstration of the video sequence after 100 mm
            # insertion: lift, P flip, Q alignment, recovery, home.
            limit={1:0,2:1,3:3}[self.level[j]]
            self.phase[j]+=1
            phase=self.phase[j]
            if phase<=limit:
                self.command_slide(j,[self.lift_distance(self.level[j]),90. if phase>=2 else 0.,30. if phase>=3 else 0.])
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
            self.update_assembly(d,side,bool(down&self.CONFIRM and side==j),bool(keys&64))
            self.drive_mechanism(d,side)
        for side,deadline in enumerate(self.abort_at):
            if deadline is not None and d.time>=deadline:
                if self.sync_owner==side:
                    self.sync_deadline=d.time
                elif self.target[side] and self.stage[side]!=self.RECOVERING:
                    self.recover(d,side)
                self.abort_at[side]=None
        self.update_sync(d)

    def status(self):
        j=self.side
        return (1 | j<<1 | int(self.base[j]>=1.)<<2 | int(self.stop[j])<<3 |
                int(self.target[j])<<4 | int(self.moving)<<5 | self.count[j]<<6 |
                int(self.left<=240)<<9 | int(self.open[j] and self.base[j]<1.)<<11 |
                (self.level[j]&3)<<14)
