"""Integration tests for RMUC practice referee extensions."""
import sys
from pathlib import Path
import mujoco as mj

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
import practice as p
from heavy_weapon import FIRE

m=p.build(True,(3.8,-4.3,-.09),"heavy_42mm","engineer_v27")
d=mj.MjData(m)

def reset(competition=True):
    d.time=0.
    game=p.Round(m,d,"stationary",competition)
    game.field.started=0.
    game.referee.update(d)
    return game,game.referee

def tick(r,t):
    d.time=t
    r.field.left=420-int(t)
    r.update(d)

game,r=reset(False)
for i in range(4):
    tick(r,.32*i)
    game.projectiles.fire(d)
assert r.shots[0]==4 and r.heat[0]==310 and not r.can_fire(0)
tick(r,3.999)
assert r.heat[0]==10 and not r.can_fire(0)
tick(r,4)
assert r.can_fire(0)
r.fired(0,4,16.5)
assert r.can_fire(0)
r.fired(0,4,18)
tick(r,18.99)
assert not r.can_fire(0)
tick(r,19)
assert r.can_fire(0)
r.fired(0,19,18.01)
r.die(0,19)
r.revive(0,19,True)
tick(r,40)
assert not r.can_fire(0)
game,r=reset(False)
for _ in range(5):
    r.fired(0,0)
tick(r,20)
assert not r.can_fire(0)
print("PASS physical burst, 10 Hz cooldown, thermal and muzzle locks")
