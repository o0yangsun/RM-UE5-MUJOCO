"""Timed training objectives, evaluated from simulated round state."""
class Drill:
    # index, time budget
    specs={"store":(1,90),"assemble":(2,180),"hits":(3,60)}

    def __init__(self,name):
        self.index,self.limit=self.specs[name]
        self.status=0  # waiting / running / completed / expired
        self.elapsed=0.
        self.progress=0
        self.carried=None
        self.rest_since=None
        self.rest_slot=None

    def update(self,game,now):
        field=game.field
        if self.status>=2 or field.started is None:
            return
        self.status=1
        self.elapsed=max(0.,now-field.started)
        if self.elapsed>self.limit:
            self.elapsed=self.limit
            self.status=3
            return
        if self.index==1:
            h=game.handling
            if game.training_cell.assisted:
                self.carried=None
            elif h.grasp is not None:
                self.carried=h.grasp
            slot=h.slots.index(self.carried) if (self.carried is not None and h.grasp is None
                                                 and self.carried in h.slots) else None
            if slot is None or slot!=self.rest_slot:
                self.rest_since=now
            self.rest_slot=slot
            self.progress=int(self.carried is not None)
            if slot is not None and now-self.rest_since>=1:
                self.progress=2
        elif self.index==2:
            self.progress=min(2,len(field.events)*2)
        else:
            self.progress=min(2,game.referee.hits[0])
        if self.progress==2:
            self.status=2
        elif game.referee.result>=0:
            self.status=3

    def record(self):
        return (120,1|(self.index<<1)|(self.status<<3),
                (self.elapsed*.01,-self.limit*.01,self.progress*.01),(1.,0.,0.,0.))
