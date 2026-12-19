"""Verify packet framing and optionally read the real seven-axis controller."""
from pathlib import Path
import argparse
import json
import sys
import time

import mujoco as mj
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"bridge"))
from feetech_input import Controller, PositionParser, read_packet, tick_delta
from practice import Round, STOW, build


def status(servo_id,position):
    payload=bytes((servo_id,4,0))+position.to_bytes(2,"little")
    return b"\xff\xff"+payload+bytes((~sum(payload)&255,))


def packet_checks():
    parser=PositionParser()
    good=status(7,3517)
    corrupted=bytearray(status(1,2048))
    corrupted[-1]^=1
    assert parser.feed(b"\x12"+read_packet(1)+bytes(corrupted)+good[:3])==[]
    assert parser.feed(good[3:]+status(2,2048))==[(7,3517),(2,2048)]
    assert tick_delta(5,4090)==11 and tick_delta(4090,5)==-11
    print("PASS serial framing, checksum, fragmented response and wrap")
    path=ROOT/"bridge/controller.json"
    if not path.is_file(): path=ROOT/"bridge/controller.example.json"
    config=json.loads(path.read_text(encoding="utf-8"))
    virtual=Controller.__new__(Controller)
    virtual.reference=STOW
    virtual.zero=config["zero_ticks"] or [2048]*7
    virtual.directions=config["directions"]
    virtual.grip_span=config["grip_span_ticks"]
    raw=virtual.zero.copy()
    raw[0]=(raw[0]+256)%4096
    raw[1]=(raw[1]+256)%4096
    raw[3]=(raw[3]+256)%4096
    raw[5]=(raw[5]+256)%4096
    raw[6]=(raw[6]+virtual.directions[6]*virtual.grip_span//2)%4096
    virtual.sample=(time.monotonic(),raw)
    joints,grip=virtual.targets()
    for axis in (0,1,3,5):
        assert abs(joints[axis]-STOW[axis]+np.pi/8)<1e-6
    assert abs(grip-.0175)<.0001
    initial=joints[5]
    for i in range(20):
        raw=raw.copy()
        raw[5]=(raw[5]+512)%4096
        virtual.sample=(time.monotonic()+i*1e-6,raw)
        joints,_=virtual.targets()
        assert abs(joints[5]-(initial-(i+1)*np.pi/4))<1e-6
    virtual.sample=(time.monotonic()-1,raw)
    assert virtual.targets() is None
    print("PASS J1/J2/J4/J6 reverse directions, calibrated half-open mapping and stale-sample detection")


def live_check():
    model=build(True,(3.8,-4.3,-.09))
    data=mj.MjData(model)
    round_state=Round(model,data)
    controller=Controller(ROOT/"bridge/controller.json",STOW)
    try:
        deadline=time.monotonic()+6
        while controller.targets() is None and time.monotonic()<deadline:
            time.sleep(.025)
        sample=controller.targets()
        assert sample is not None,"No complete controller sample"
        joints,grip=sample
        print("raw ticks",controller.sample[1])
        print("target degrees",np.round(np.degrees(joints),2),"grip metres",grip)
        for _ in range(300):
            round_state.control(data,64,joints)
            mj.mj_step(model,data,nstep=2)
            mj.mj_kinematics(model,data)
        player=round_state.player
        angles=data.qpos[player.joint_q]
        measured=data.joint("robot/Joint_gripper_up").qpos[0]
        print("measured degrees",np.round(np.degrees(angles),2),"grip metres",measured)
        target=np.array([np.clip(x,lo,hi) if limited else x for x,(lo,hi),limited in
                         zip(joints,model.actuator_ctrlrange[player.arm_acts],model.actuator_ctrllimited[player.arm_acts])])
        assert np.max(np.abs(angles-target))<.12
        assert abs(measured-.035)<.006
        for _ in range(125):
            round_state.control(data,0,joints)
            mj.mj_step(model,data,nstep=2)
            mj.mj_kinematics(model,data)
        assert abs(data.joint("robot/Joint_gripper_up").qpos[0])<.006
        print("PASS live six-axis input and keyboard open/close independent of J7")
    finally:
        controller.close()


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--live",action="store_true")
    args=parser.parse_args()
    packet_checks()
    if args.live:
        live_check()
