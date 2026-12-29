"""Contact telemetry only. No pose corrections or attachment constraints."""
import mujoco as mj
import numpy as np

from field_layout import NORMAL, TRAIN_CELL


class Handling:
    def __init__(self, model, field, training):
        self.m=model
        self.cells=field.cells
        self.training=training
        self.pads=[model.geom("robot/pad_"+s).id for s in ("up","down")]
        self.trays=[model.geom("robot/store_"+s+"_tray").id for s in ("left","right")]
        self.sensors={g:i for i,g in enumerate(self.pads+self.trays)}
        self.watch=np.zeros(model.ngeom,dtype=bool)
        self.watch[self.pads+self.trays]=True
        self.units={g:k for k,b in self.cells.items()
                    for g in range(model.body_geomadr[b],model.body_geomadr[b]+model.body_geomnum[b])}
        self.force=np.zeros(6)
        self.grasp=None
        self.gentle=False
        self.pressure=0.
        self.slots=[None,None]
        self.active=False
        self.last_contact=-1.
        self.last_seated=[-1.,-1.]

    def measure(self,d):
        # Only contacts on the same unit can form an opposed grip. A glancing
        # hit on either end flange must not register as a grasp on the waist.
        forces={}
        self.active=False
        pairs=d.contact.geom
        # Preserve MuJoCo contact order and indices for force queries.
        for i in np.flatnonzero(self.watch[pairs[:,0]] | self.watch[pairs[:,1]]):
            a,b=pairs[i]
            if a in self.sensors:
                idx,k=self.sensors[a],self.units.get(b)
            elif b in self.sensors:
                idx,k=self.sensors[b],self.units.get(a)
            else:
                continue
            if k is None:
                continue
            body=self.cells[k]
            axis=d.xmat[body].reshape(3,3)@NORMAL[k]
            if idx<2:
                self.active=True
                if abs((d.contact.pos[i]-d.xpos[body])@axis)>.046:
                    continue
                mj.mj_contactForce(self.m,d,i,self.force)
                forces.setdefault(k,[0.,0.])[idx]+=self.force[0]
            else:
                slot=idx-2
                tray=self.trays[slot]
                R=d.geom_xmat[tray].reshape(3,3)
                x,y,z=R.T@(d.xpos[body]-d.geom_xpos[tray])
                if abs(x)<.043 and abs(y)<.025 and .065<z<.097 and abs(axis@R[:,2])>.94:
                    self.slots[slot]=k
                    self.last_seated[slot]=d.time
        for i,t in enumerate(self.last_seated):
            if d.time-t>.048:
                self.slots[i]=None
        self.pressure,key=max(((min(f),k) for k,f in forces.items()),default=(0.,None))
        if self.training.assisted:
            self.grasp=TRAIN_CELL
        elif self.pressure>.3:
            self.grasp=key
            self.last_contact=d.time
        elif d.time-self.last_contact>.032:
            self.grasp=None
        self.training.held=self.grasp==TRAIN_CELL

    def flags(self):
        return (int(self.training.visible) | (int(self.grasp is not None)<<1)
                | (int(self.training.assisted)<<2) | (int(self.slots[0] is not None)<<3)
                | (int(self.slots[1] is not None)<<4) | (min(255,round(self.pressure))<<5)
                | (int(self.gentle)<<13))
