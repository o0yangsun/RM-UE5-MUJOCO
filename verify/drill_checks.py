"""Drill lifecycle and completion gates."""
import sys
from pathlib import Path
from types import SimpleNamespace as State
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
from drills import Drill

h=State(slots=[None,None],grasp=None)
g=State(field=State(started=None,events=[]),referee=State(hits=[0,0],result=-1),
        handling=h,training_cell=State(assisted=False))
task=Drill("store")
task.update(g,5)
assert task.status==0
g.field.started=5
h.grasp=58
task.update(g,6)
h.slots[0]=58
task.update(g,8)
assert task.progress==1
h.grasp=None
task.update(g,9)
h.slots=[None,58]
task.update(g,9.9)
task.update(g,10.1)
assert task.status==1
task.update(g,11)
assert task.status==2 and task.elapsed==6
task=Drill("hits")
g.referee.hits[0]=1
task.update(g,64)
assert task.progress==1
task.update(g,66)
g.referee.hits[0]=2
task.update(g,67)
assert task.status==3
task=Drill("hits")
task.update(g,65)
assert task.status==2
task=Drill("assemble")
g.field.events=[(0,1)]
task.update(g,10)
assert task.status==2 and task.record()[0]==120
print("PASS release dwell, slot switch, expiry, deadline hit and assembly")
