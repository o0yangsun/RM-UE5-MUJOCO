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

game,r=reset()
game.projectiles.fire(d)
assert not r.shots[0]
game.control(d,1<<22,[0.]*6)
game.control(d,1<<22,[0.]*6)
assert r.coins[0]==650 and r.ammo[0]==0 and r.purchased[0]==10
tick(r,5.99)
assert not r.can_fire(0)
tick(r,6)
game.projectiles.fire(d)
assert r.ammo[0]==9 and not r.order(0,6)
r.hp[0]=120
assert not r.order(0,11.99,True)
tick(r,12)
assert r.order(0,12,True) and r.coins[0]==596
tick(r,18)
assert r.hp[0]==480
assert r.order(0,18,True)
r.hp[0]=0
r.die(0,19)
assert r.heal_due[0] is None
game,r=reset()
d.xpos[game.player.base,:2]=[-13.201,-6.553]
tick(r,1)
r.purchased[0]=99
assert r.order(0,1) and not r.order(0,1)
assert r.coins[0]==790 and r.ammo[0]==1
print("PASS competition ammo, edge-triggered purchase, six-second delivery, healing and quota")

game,r=reset()
d.xpos[game.player.base,:2]=[-11.624,0]
tick(r,.1)
assert r.protection[0]==.5 and r.local_shop[0]
r.zone_control[0][0]=1
r.base_hp[0]=4000
d.xpos[game.player.base,:2]=[-7.45,0]
r.heat[0]=100.
tick(r,.2)
assert r.zone[0]==6 and r.heat[0]==82.5 and r.reserve[0]==500
r.ammo[0]=1
r.fired(0,.2)
assert r.reserve[0]==490 and r.ammo[0]==1
d.xpos[game.player.base,:2]=[0,0]
tick(r,.3)
assert r.reserve[0]==0 and r.bonus_cooling[0]==0
d.xpos[game.player.base,:2]=[-7.45,0]
tick(r,.4)
assert r.reserve[0]==490
for t in (0,1):
    d.xpos[r.drivers[t].base,:2]=[.7,-.7]
tick(r,.5)
assert r.zone==[0,0]
d.xpos[game.bot.base,:2]=[6,3]
tick(r,.6)
assert r.protection[0]==.25
r.zone_control[0][1]=0
tick(r,181)
d.xpos[game.player.base,:2]=[7.45,0]
for i in range(1,52):
    tick(r,181+i*.1)
assert r.zone[0]==7 and 4.9<r.fort_progress[1]<5.2
d.xpos[game.player.base,:2]=[0,0]
tick(r,188)
assert r.fort_progress[1]>4
tick(r,190)
assert r.fort_progress[1]==0
d.xpos[game.player.base,:2]=[7.45,0]
for i in range(1,102):
    tick(r,190+i*.1)
assert game.field.open[0]
print("PASS local shops, central exclusivity, fortress cooling, reserve, grace and base exposure")

game,r=reset()
r.coins[0]=149
assert not r.order(0,0) and r.ammo_due[0] is None
r.coins[0]=150
assert r.order(0,0) and r.coins[0]==0
assert not r.order(0,0,True)
tick(r,6)
assert r.ammo[0]==10
r.result=1
assert not r.order(0,8)
print("PASS insufficient funds, exact balance and post-match lock")
