"""Local 10 Hz practice log. Only numerical simulation data leaves the loop."""
import json
from pathlib import Path


class Recorder:
    def __init__(self,path):
        self.path=path
        self.last=-1
        self.start=None
        self.round=0

    def sample(self,g,d,drill):
        start=g.field.started
        if start is None:
            return
        if start!=self.start:
            self.round+=1
            self.start=start
            self.last=-1
        t=d.time-start
        tick=int(t*10)
        if tick<=self.last:
            return
        self.last=tick
        r=g.referee
        def car(i):
            drv=r.drivers[i]
            x,y=d.xpos[drv.base,:2]
            p=drv.chassis.power
            return [round(float(x),3),round(float(y),3),int(r.hp[i]),int(r.shots[i]),int(r.hits[i]),
                    int(r.damage[i]),int(r.coins[i]),round(p.input_w),round(p.buffer,1),
                    round(p.fraction*100),int(r.kills[i]),int(r.control[i]),int(r.ammo[i]),
                    round(r.heat[i]),int(p.trips),int(r.zone[i])]
        row=[self.round,round(t,3),car(0),car(1),len(g.field.events),int(g.flags.get(44,0)),
             drill.index if drill else 0,drill.status if drill else 0,int(r.result)]
        try:
            with self.path.open("a",encoding="ascii") as out:
                out.write(json.dumps(row,separators=(",",":"),allow_nan=False)+chr(10))
        except OSError as exc:
            print("Review recording disabled:",exc,flush=True)
            self.last=float("inf")
        if r.result>=0:
            self.last=float("inf")


def render(source,destination):
    if not source.exists():
        return False
    samples=[]
    for line in source.read_text(encoding="ascii").splitlines():
        try:
            samples.append(json.loads(line))
        except json.JSONDecodeError:
            continue  # The publisher can exit mid-write on Windows.
    if not samples:
        return False
    template=Path(__file__).with_name("review.html").read_text(encoding="utf8")
    destination.parent.mkdir(parents=True,exist_ok=True)
    payload=json.dumps(samples,separators=(",",":")).replace("<",chr(92)+"u003c")
    destination.write_text(template.replace("__DATA__",payload),encoding="utf8")
    return True
