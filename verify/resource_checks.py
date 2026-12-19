"""Verify field kinematics, timing, inventory and T reset in MuJoCo."""
from pathlib import Path
import sys
import math
import numpy as np
import mujoco as mj
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
import practice as p
from field_layout import ARM,NORMAL,ORIGINS,FRAME
from rmuc_field import Field,CORE_LIFT

def main():
    m=p.build(True,(3.8,-4.3,-.09))
    d=mj.MjData(m)
    r=p.Round(m,d)
    def run(k,n):
        for i in range(n):
            r.control(d,k,p.STOW)
            mj.mj_step(m,d,nstep=2)
            mj.mj_kinematics(m,d)
            r.update(d,k)
    def pos(k):
        return d.body("field/part"+str(k)).xpos.copy()
    run(0,125)
    assert r.field.left==420 and all(np.linalg.norm(pos(k)-ORIGINS[k])<.001 for k in range(58,70))
    run(Field.START,650)
    old=r.field.post[0]
    run(0,125)
    assert math.isclose(abs(r.field.post[0]-old),.8*math.pi,abs_tol=.001)
    assert r.field.post[0]==r.field.post[1]
    assert abs(abs(r.field.angle)-6.2*math.pi/3)<.015
    run(Field.BASE | Field.CORE,340)
    assert r.field.stop==[False,True] and r.field.open==[True,False]
    assert np.linalg.norm(pos(46)-ORIGINS[46])>.16
    assert np.linalg.norm(pos(52)-ORIGINS[52])>.18
    assert np.linalg.norm(pos(55)-ORIGINS[55])<.001
    run(Field.RELEASE,45)
    assert sum(d.eq_active[r.field.locks])==11 and np.linalg.norm(pos(58)-ORIGINS[58])>.01
    # Apply a measured axial load to a different slot. A sub-threshold load
    # must hold, a larger outward load must release that particular cell.
    slot=3
    cell=r.field.cell_bodies[slot]
    d.xfrc_applied[cell,:3]=8*NORMAL[58+slot]
    run(0,3)
    assert d.eq_active[r.field.locks[slot]]
    d.xfrc_applied[cell,:3]=12*NORMAL[58+slot]
    run(0,3)
    d.xfrc_applied[cell,:3]=0
    assert not d.eq_active[r.field.locks[slot]] and r.field.count==[4,6]
    run(Field.RELEASE,10)
    assert not d.eq_active[r.field.locks[1]] and r.field.count==[3,6]
    run(Field.TEAM,1)
    run(Field.CORE,330)
    assert np.linalg.norm(pos(55)-ORIGINS[55])>.18
    for j in range(2):
        arm=ARM[j]
        for i,k in enumerate([53+j*3,54+j*3]):
            rot=d.body("field/part"+str(k)).xmat.reshape(3,3)
            end=pos(k)+rot@(arm[i+1]-arm[i])
            target=pos(k+1) if i==0 else pos(k-2)+d.body("field/part"+str(k-2)).xmat.reshape(3,3)@(arm[2]-arm[3])
            assert np.linalg.norm(end-target)<.0001
    # Level 3 demonstration reproduces the video: the core remains fixed
    # while the carriage lifts 100 mm and the separate pin flips/rotates.
    run(0,2)
    run(Field.CORE|32768,330)
    assert r.field.level[1]==2
    carriage=pos(71)
    run(0,2);run(Field.RELEASE|32768,170)
    assert abs(np.linalg.norm(pos(71)-carriage)-CORE_LIFT[2])<.001
    run(0,2)
    run(Field.CORE|32768,330)
    assert r.field.level[1]==3
    core=pos(55)
    carriage=pos(71)
    old_rot=d.body("field/part73").xmat.reshape(3,3).copy()
    run(0,2);run(Field.RELEASE|32768,170)
    assert np.linalg.norm(pos(55)-core)<.001
    assert abs(np.linalg.norm(pos(71)-carriage)-CORE_LIFT[3])<.001
    run(0,2);run(Field.RELEASE|32768,170)
    pin_rot=d.body("field/part73").xmat.reshape(3,3).copy()
    normal=-FRAME[:,0]
    assert abs((old_rot@normal)@(pin_rot@normal))<.001
    run(0,2);run(Field.RELEASE|32768,170)
    q_rot=d.body("field/part73").xmat.reshape(3,3)
    # The flipped pin sweeps 30 degrees in the stationary face disk plane.
    assert math.isclose(float((q_rot@normal)@(pin_rot@normal)),math.cos(math.pi/6),abs_tol=.001)
    assert abs(float((q_rot@normal)@(old_rot@normal)))<.001
    assert math.isclose(float(np.trace(pin_rot.T@q_rot)),1+2*math.cos(math.pi/6),abs_tol=.001)
    run(0,2);run(Field.RELEASE|32768,330)
    run(0,2);run(Field.RELEASE|32768,330)
    assert np.linalg.norm(pos(55)-ORIGINS[55])<.001 and np.linalg.norm(pos(73)-ORIGINS[73])<.001
    r.field.started=d.time-180.1
    run(Field.RUNE,10)
    assert all(r.field.stop) and r.field.moving
    r=p.Round(m,d)
    run(0,125)
    assert all(d.eq_active[r.field.locks]) and not any(r.field.open) and r.field.count==[6,6]
    assert CORE_LIFT[2]==CORE_LIFT[3]==.15
    print("PASS dual cores, L2/L3 lift 150 mm, P 90 deg, Q 30 deg disk sweep, recovery and reset")

if __name__=="__main__":
    main()
