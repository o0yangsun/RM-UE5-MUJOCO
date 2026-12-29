"""Check the actual practice publisher using two private localhost UDP ports."""
from pathlib import Path
import math
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "bridge"))
import car_control as cc
import protocol as wire
from practice import STOW
from review import render


def check():
    with tempfile.TemporaryDirectory() as work, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx:
        rx.bind(("127.0.0.1", 0))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as temp:
            temp.bind(("127.0.0.1", 0))
            dst = temp.getsockname()
        cmd = [sys.executable,"-B","-X","utf8",ROOT/"bridge/mj_publisher.py","--practice",
               "--control-port",str(dst[1]),"--port",str(rx.getsockname()[1]),
               "--review","track.jsonl","--drill","store","--hz","125","--seconds","7","--quiet"]
        p = subprocess.Popen(cmd, cwd=work)
        samples = {}
        parts = {}
        rx.settimeout(1)
        deadline = time.monotonic()+120
        try:
            while time.monotonic()<deadline:
                try:
                    packet = rx.recv(4096)
                except socket.timeout:
                    if p.poll() is not None:
                        break
                    continue
                seq, stamp, *_ = wire.decode_header(packet)
                t = stamp/1e6
                bodies=parts.setdefault(seq,{})
                bodies.update({i:(flags,pos) for i,flags,pos,_ in wire.decode_bodies(packet)})
                if len(bodies)!=83:
                    continue
                del parts[seq]
                assert bodies[120][0]&7==3 and bool(bodies[120][0]&8)==bool(bodies[43][0]&1024)
                flags,pos = bodies[1]
                score = (bodies[44][0]>>2)&1
                clock = bodies[43][0]
                assert bodies[100][1][0]==4. and bodies[101][1][0]==4.
                for channel in (114,115):
                    power,neg_buffer,cap=bodies[channel][1]
                    assert power>=0 and -60.001<=neg_buffer<=0 and 0<=cap<=100.001
                if .53<t<.55:
                    assert bodies[120][0]&8, "P must start timed storage before any movement"
                samples[seq] = (pos,score,(clock>>1)&511, bool(clock&1024),(bodies[44][0]>>6)&7)
                # Open the base, drive sideways, then disconnect without releasing A.
                key = (0 if t<.5 else cc.KEY_SPAWN if t<.55 else cc.KEY_W | 1024 if t<1.27 else cc.KEY_A if t<2.35
                       else None if t<4.5 else 128 if t<4.75 else 0)
                if key is not None:
                    rx.sendto(cc.encode(key,STOW),dst)
                if seq>=875:
                    break
            assert p.wait(timeout=10)==0
        finally:
            if p.poll() is None:
                p.terminate()
                p.wait()
        report=Path(work)/"review.html"
        trace=Path(work)/"track.jsonl"
        with trace.open("a") as out:
            out.write("[0,")
        assert render(trace,report)
        html=report.read_text(encoding="utf8")
        assert "__DATA__" not in html and "const samples=[[1," in html
        print("PASS recorded live review and ignored interrupted final row")
        def at(seconds):
            return samples[min(samples, key=lambda seq:abs(seq-seconds*125))]
        assert samples and len(samples)>=850, len(samples)
        drift = math.dist(at(3.1)[0],at(4.4)[0])
        for t in (.4,1.5,2.6,4.4,6.8):
            print(t,at(t))
        print(f"frames={len(samples)} / 875  coast after braking={drift*1000:.2f}mm")
        assert at(.4)[1:]==(0,420,False,6)
        assert at(4.4)[1]==1 and at(4.4)[3] and at(4.4)[4]>0 and at(4.4)[2]<420
        assert drift < .01
        assert math.dist(at(.4)[0],at(6.8)[0]) < .005
        assert at(6.8)[1:]==(0,420,False,6)
        print("PASS: base armor, resource count, countdown, watchdog stop, reset")


if __name__=="__main__":
    check()
