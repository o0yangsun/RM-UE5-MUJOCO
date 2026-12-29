"""Exercise the autonomous blue chassis through physical wheel commands."""
from pathlib import Path
import sys
import mujoco as mj
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
import practice as p

m=p.build(True,(3.8,-4.3,-.09),"engineer_v27","heavy_42mm")
d=mj.MjData(m)
game=p.Round(m,d,"sparring")
def run(n):
    for _ in range(n):
        game.control(d,0,p.STOW)
        game.advance(d,round(.008/m.opt.timestep))
    assert not d.warning.number.any()
run(100)
assert game.sparring.state=="waiting" and game.referee.shots[1]==0
game.field.started=d.time
start=d.xpos[game.bot.base,:2].copy()
run(165)
turn=d.xpos[game.bot.base,:2].copy()
run(210)
pos=d.xpos[game.bot.base,:2].copy()
print("position",start,turn,pos,"shots",game.referee.shots)
assert np.linalg.norm(turn-start)>.25 and np.linalg.norm(turn-pos)>.25 and game.referee.shots[1]>0
game.referee.hp[1]=90
run(18)
shots=game.referee.shots[1]
run(140)
assert game.sparring.state=="recover" and shots==game.referee.shots[1]
assert d.xpos[game.bot.base,0]>pos[0]
print("PASS sparring start gate, physical movement, firing and retreat")
