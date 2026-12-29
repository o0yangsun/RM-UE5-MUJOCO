"""Reduced Mecanum contact model and chassis-only electrical metering.

The roller constraint is resolved at the measured contact patch. The motor
acts through a wheel DOF, never by prescribing the floating base velocity.
"""
import math
import mujoco as mj
import numpy as np


class ChassisPower:
    """Simulation-time accounting. The capacitor is upstream of the motors
    and downstream of the referee's chassis power meter.
    """
    PERIOD=.1
    BUFFER_J=60.
    LIMIT_W=50.
    CHARGE_W=26.
    DISCHARGE_W=125.
    EFFICIENCY=.92

    def __init__(self,farads=4.,voltage=24.,minimum=12.):
        # Only energy above the converter's low-voltage threshold is usable.
        self.capacity=.5*farads*(voltage**2-minimum**2)
        self.energy=self.capacity
        self.buffer=self.BUFFER_J
        self.limit=self.LIMIT_W
        self.input_w=self.demand_w=0.
        self.cap_w=0.
        self.tripped_until=-1.
        self.now=None
        self.phase=0.
        self.excess_j=0.
        self.trips=0

    @property
    def fraction(self):
        return self.energy/self.capacity if self.capacity else 0.

    @property
    def remaining(self):
        return max(0.,self.tripped_until-self.now) if self.now is not None else 0.

    def death(self,now):
        self.buffer=self.BUFFER_J
        self.phase=self.excess_j=0.
        self.now=now
        self.demand_w=self.input_w=self.cap_w=0.

    def advance(self,now):
        # Integrate the preceding sample. Split at 100 ms boundaries so
        # the 8 ms control interval never stretches a referee tick to 104 ms.
        start=now if self.now is None else self.now
        self.now=now
        while now-start>1e-10:
            dt=min(now-start,self.PERIOD-self.phase)
            off=start<self.tripped_until-1e-10
            if off:
                dt=min(dt,self.tripped_until-start)
            draw=0. if off else self.demand_w
            self.cap_w=0.
            if draw>self.limit:
                self.cap_w=min(draw-self.limit,self.DISCHARGE_W,self.energy*self.EFFICIENCY/dt)
                self.energy=max(0.,self.energy-dt*self.cap_w/self.EFFICIENCY)
                if self.energy<1e-9:
                    self.energy=0.
            elif not off and self.buffer>=self.BUFFER_J and draw>0.:
                charge=min(self.limit-draw,self.CHARGE_W,(self.capacity-self.energy)/(dt*self.EFFICIENCY))
                self.energy=min(self.capacity,self.energy+charge*dt*self.EFFICIENCY)
                self.cap_w=-charge
            self.input_w=draw-self.cap_w
            self.excess_j+=(self.input_w-self.limit)*dt
            self.phase+=dt
            start+=dt
            if self.phase>=self.PERIOD-1e-10:
                self.buffer=min(self.BUFFER_J,max(0.,self.buffer-self.excess_j))
                if self.buffer<1e-8 and self.excess_j>0. and not off:
                    self.buffer=0.
                    self.tripped_until=start+5.
                    self.trips+=1
                    self.demand_w=self.input_w=self.cap_w=0.
                self.phase=self.excess_j=0.


def configure_motors(model,acts,radius):
    """Convert just the simulation wheel speed servos to torque actuators."""
    dofs=model.jnt_dofadr[model.actuator_trnid[acts,0]]
    model.actuator_gainprm[acts,0]=1.
    model.actuator_biastype[acts]=mj.mjtBias.mjBIAS_NONE
    model.actuator_biasprm[acts,:]=0.
    model.actuator_ctrlrange[acts]=[-3.,3.]
    model.actuator_forcerange[acts]=[-3.,3.]
    # Effective inertia and viscous losses reflected through a gearbox.
    model.dof_armature[dofs]=2.2*radius**2
    model.dof_damping[dofs]=4.5*radius**2
    return dofs


class WheelDrive:
    def __init__(self,driver):
        self.car=driver
        self.watch=np.zeros(driver.model.ngeom,dtype=bool)
        self.watch[list(driver.wheel_index)]=True
        self.dofs=configure_motors(driver.model,driver.wheel_acts,driver.radius)
        self.torque=np.zeros(4)
        self.slip=np.zeros(4)
        self.traction=np.zeros(4)
        self.points=np.zeros((4,3))
        self.normals=np.zeros((4,3))
        self.grip=np.zeros(4)
        self.speed=np.zeros(4)
        self.power=ChassisPower()
        self.enabled=True
        self.brake_xy=None
        self.sprinting=False
        self.command=(0.,0.)
        self.last_drive=None
        self.tipped=False
        self.rescuing=False
        self.rescue_start=None
        self.assist=np.zeros(6)

    def righting(self,d,requested):
        """Training-only external rescue. Keep gravity and contact active."""
        car=self.car
        base=d.xfrc_applied[car.base]
        base-=self.assist
        self.assist.fill(0.)
        R=d.xmat[car.base].reshape(3,3)
        up=R@car.local_up
        self.tipped=up[2]<.45
        if not requested or not self.enabled or (not self.tipped and not self.rescuing):
            self.rescue_start=None
            self.rescuing=False
            return
        if self.rescue_start is None:
            self.rescue_start=d.time
        if d.time-self.rescue_start<.7:
            return
        self.rescuing=True
        # A virtual lifting sling unloads the chassis while a bounded torque
        # rolls it upright. Releasing the key immediately removes both.
        axis=np.array([up[1],-up[0],0.])
        sine=math.hypot(*axis[:2])
        if sine<.03 and up[2]<0:
            axis=R[:,0].copy()
            axis[2]=0.
        axis/=max(.03,np.linalg.norm(axis))
        omega=R@d.qvel[car.v+3:car.v+6]
        if up[2]>.97 and np.linalg.norm(omega[:2])<.65:
            self.rescuing=False
            self.rescue_start=None
            return
        angle=math.atan2(sine,up[2])
        self.assist[2]=car.mass*9.81*min(.78,angle*.8)
        self.assist[3:5]=np.clip(32*angle*axis[:2]-8*omega[:2],-36.,36.)
        base+=self.assist

    def contacts(self,d):
        car=self.car
        car.loads.fill(0.)
        self.points.fill(0.)
        self.normals.fill(0.)
        self.grip.fill(0.)
        pairs=d.contact.geom
        # Preserve MuJoCo contact order and indices for force queries.
        for k in np.flatnonzero(self.watch[pairs[:,0]] | self.watch[pairs[:,1]]):
            a,b=pairs[k]
            j=car.wheel_index.get(a)
            other=b
            if j is None:
                j=car.wheel_index.get(b)
                other=a
            if j is None or abs(d.contact.frame[k,2])<.55:
                continue
            mj.mj_contactForce(car.model,d,k,car.wrench)
            load=max(0.,car.wrench[0])
            car.loads[j]+=load
            self.points[j]+=load*d.contact.pos[k]
            n=d.contact.frame[k,:3]
            self.normals[j]+=math.copysign(load,n[2])*n
            self.grip[j]+=load*min(1.,car.model.geom_friction[other,0])

    def drive(self,d,vx,vy,wz):
        car=self.car
        self.contacts(d)
        power=self.power
        power.advance(d.time)
        upright=d.xmat[car.base,6:9]@car.local_up
        on=self.enabled and not power.remaining and not self.rescuing and upright>.45
        yaw=car._yaw(d.qpos[car.q+3:car.q+7])
        c,s=math.cos(yaw),math.sin(yaw)
        wx,wy,wz_world=d.qvel[car.v:car.v+3]
        car.yaw_rate=d.xmat[car.base,6:9]@d.qvel[car.v+3:car.v+6]
        if wz or car.loads.sum()<1 or not on:
            car.heading=yaw
        err=math.remainder(car.heading-yaw,math.tau)
        turn=wz+max(-1.,min(1.,4.*err))
        # Limit requested acceleration to avoid unloading the front roller
        # pair before the wheel speed loop sees the first encoder sample.
        dt=0. if self.last_drive is None else max(0.,min(.02,d.time-self.last_drive))
        self.last_drive=d.time
        if not on:
            vx=vy=0.
        if vx or vy:
            fx,fy=self.command
            gain=min(1.,dt*(3.7 if car.heavy else 5.5)/max(1e-9,math.hypot(vx-fx,vy-fy)))
            vx,vy=fx+gain*(vx-fx),fy+gain*(vy-fy)
        self.command=(vx,vy)
        body_x,body_y=d.xpos[car.base,:2]
        if vx or vy or wz or car.loads.sum()<1 or not on:
            self.brake_xy=None
        elif self.brake_xy is None:
            if math.hypot(wx,wy)<.035:
                self.brake_xy=(body_x,body_y)
        else:
            dx,dy=self.brake_xy[0]-body_x,self.brake_xy[1]-body_y
            if dx*dx+dy*dy>.03**2:
                self.brake_xy=None
            else:
                vx=8.*(dx*c+dy*s)
                vy=8.*(dy*c-dx*s)
        self.torque.fill(0.)
        self.traction.fill(0.)
        self.slip.fill(0.)
        demand=3. if on else 0.
        radius=car.radius
        # The turret turns freely, leaving the heavy base with a small
        # effective yaw inertia. Reduce the yaw component of tire shear
        # to avoid alternating traction at 125 Hz.
        shear_k=70.
        yaw_slip=0.
        if car.heavy:
            yaw_slip=sum(d.qvel[v]*spin*side for v,spin,side in zip(self.dofs,car.spin,car.sides))*radius*.25+car.yaw_rate*car.lever
            yaw_slip*=.85
        for j,(body,act,sign,side,spin) in enumerate(zip(
                car.wheels,car.wheel_acts,car.strafe,car.sides,car.spin)):
            # The roller's free direction is perpendicular to (1, sign).
            # Surface velocity mismatch creates tire shear and reaction torque.
            u,v=c-s*sign,s+c*sign
            omega=spin*d.qvel[self.dofs[j]]
            self.speed[j]=omega
            target=vx+sign*vy-side*car.lever*turn
            target=max(-2.5,min(2.5,target))
            speed=radius*omega
            gravity=0.
            d.xfrc_applied[body,:]=0.
            load=car.loads[j]
            if load>.01 and upright>.6:
                x,y,z=self.points[j]/load
                nx,ny,nz=self.normals[j]/load
                # Project onto the local slope tangent, including the
                # associated vertical force when climbing.
                w=-(nx*u+ny*v)/max(.55,nz)
                ground=u*(wx-(y-body_y)*car.yaw_rate)+v*(wy+(x-body_x)*car.yaw_rate)+w*wz_world
                gravity=-.5*car.mass*.25*9.81*(nx*u+ny*v)
                self.slip[j]=speed-ground
                bound=self.grip[j]/math.sqrt(2+w*w)
                shear=max(-bound,min(bound,shear_k*(self.slip[j]-side*yaw_slip)))
                self.traction[j]=shear
                fx,fy,fz=shear*u,shear*v,shear*w
                dx,dy,dz=x-d.xipos[body,0],y-d.xipos[body,1],z-d.xipos[body,2]
                d.xfrc_applied[body]=(fx,fy,fz,dy*fz-dz*fy,dz*fx-dx*fz,dx*fy-dy*fx)
            if on:
                # Feed forward drivetrain drag and slope load at zero slip.
                effort=85.*(target-speed)+4.5*target+gravity*(1.+85./shear_k)
                tau=max(-2.6,min(2.6,effort*radius))
                self.torque[j]=tau
                demand+=max(0.,tau*omega)/.82+2.2*tau*tau
            d.ctrl[act]=spin*self.torque[j]
        power.demand_w=demand
