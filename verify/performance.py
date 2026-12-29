"""Measure a 125 Hz control tick, including simulation, telemetry and packing."""
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"bridge"))
import practice as p
import protocol as wire
from heavy_weapon import FIRE


def bench(left,right):
    model=p.build(True,(3.8,-4.3,-.09),left,right)
    d=mj.MjData(model)
    game=p.Round(model,d,"sparring")
    ids=p.visual_ids(model)
    game.field.started=0.
    n=round(.008/model.opt.timestep)
    samples=[]
    flight=0
    for i in range(750):
        keys=(FIRE if game.player.heavy else 0) | (4 if i%240<120 else 8)
        start=time.perf_counter_ns()
        game.control(d,keys,[0.]*6 if game.player.heavy else p.STOW)
        game.advance(d,n)
        game.update(d,keys)
        payload=[(v,game.flags.get(v,1),tuple(d.xpos[k]),tuple(d.xquat[k])) for k,v in ids.items()]
        payload.extend(game.referee.records(d))
        packets=wire.encode_frame(i,round(d.time*1e6),payload)
        elapsed=(time.perf_counter_ns()-start)/1e6
        if i>=125:
            samples.append(elapsed)
        flight+=int(any(pool.active for pool in game.pools))
        assert max(map(len,packets))<=1400
    assert not d.warning.number.any() and flight>0 and abs(d.time-6)<1e-5
    print(left,right,"flight",flight,"mean/p50/p95/p99 ms",np.round([np.mean(samples),*np.percentile(samples,[50,95,99])],3),
          "over 8ms",sum(t>8 for t in samples),"/",len(samples),flush=True)


if __name__=="__main__":
    for player in ("engineer_v27","heavy_42mm"):
        bench(player,"heavy_42mm")
