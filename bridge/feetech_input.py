"""Read-only Feetech SMS/STS controller input. Never write servo registers."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import threading
import time


IDS = tuple(range(1, 8))
TICKS = 4096


def read_packet(servo_id):
    payload = bytes((servo_id, 4, 2, 56, 2))
    return b"\xff\xff" + payload + bytes((~sum(payload) & 255,))


class PositionParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        results = []
        while True:
            start = self.buffer.find(b"\xff\xff")
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == b"\xff" else b""
                break
            del self.buffer[:start]
            if len(self.buffer) < 4:
                break
            servo_id, length = self.buffer[2:4]
            if servo_id not in IDS or not 2 <= length <= 32:
                del self.buffer[0]
                continue
            size = 4 + length
            if len(self.buffer) < size:
                break
            packet = bytes(self.buffer[:size])
            if sum(packet[2:]) & 255 != 255:
                del self.buffer[0]
                continue
            del self.buffer[:size]
            # Ignore the transmitted READ instruction if the adapter echoes it.
            if packet == read_packet(servo_id):
                continue
            if length == 4 and packet[4] == 0:
                raw = int.from_bytes(packet[5:7], "little")
                if raw < TICKS:
                    results.append((servo_id, raw))
        return results


class Bus:
    def __init__(self, port, baud):
        import serial

        self.port = serial.Serial(port=None, baudrate=baud, timeout=.008, write_timeout=.1)
        self.port.dtr = False
        self.port.rts = False
        self.port.port = port
        self.port.open()
        self.parser = PositionParser()

    def close(self):
        self.port.close()

    def sweep(self):
        result = {}
        for servo_id in IDS:
            self.port.write(read_packet(servo_id))
            deadline = time.monotonic() + .055
            while time.monotonic() < deadline:
                received = self.port.read(max(1, min(512, self.port.in_waiting)))
                result.update(self.parser.feed(received))
                if servo_id in result:
                    break
        return result


def tick_delta(raw, zero):
    return (raw - zero + TICKS//2) % TICKS - TICKS//2


class Controller:
    """Background serial reader. The simulation loop never blocks on COM I/O."""
    def __init__(self, config_path, reference):
        self.config = json.loads(Path(config_path).read_text(encoding="utf-8-sig"))
        self.reference = list(reference)
        self.zero = self.config.get("zero_ticks")
        self.directions = self.config.get("directions", [1]*7)
        self.grip_span = float(self.config.get("grip_span_ticks", 550))
        if (self.zero is not None and (len(self.zero)!=7 or any(not 0<=x<TICKS for x in self.zero))
                or len(self.directions)!=7 or any(x not in (-1,1) for x in self.directions)
                or not 0 < self.grip_span <= TICKS//2):
            raise ValueError("Invalid controller calibration")
        self.stop = threading.Event()
        self.sample = None
        self.wrist_sample = None
        self.wrist_ticks = 0
        self.thread = threading.Thread(target=self._read, name="FeetechInput", daemon=True)
        self.thread.start()

    def _read(self):
        while not self.stop.is_set():
            bus = None
            try:
                bus = Bus(self.config["port"], int(self.config["baud"]))
                print("[controller] connected", self.config["port"], flush=True)
                last_complete = time.monotonic()
                while not self.stop.is_set():
                    readings = bus.sweep()
                    if len(readings) == len(IDS):
                        raw = [readings[i] for i in IDS]
                        if self.zero is None:
                            self.zero = raw
                            print("[controller] reference ticks", raw, flush=True)
                        self.sample = (time.monotonic(), raw)
                        last_complete = self.sample[0]
                    elif time.monotonic()-last_complete > 1.5:
                        raise TimeoutError("incomplete seven-axis sweep")
                    self.stop.wait(.01)
            except (OSError, TimeoutError) as exc:
                print("[controller]", exc, flush=True)
                self.stop.wait(.75)
            finally:
                if bus is not None:
                    bus.close()

    def targets(self):
        sample = self.sample
        if sample is None or time.monotonic()-sample[0] > .3:
            return None
        delta = [tick_delta(x,z)*s for x,z,s in zip(sample[1],self.zero,self.directions)]
        # J6 is continuous. Accumulate successive encoder increments instead
        # of jumping from +180 to -180 at the sensor's wrap boundary.
        previous=getattr(self,"wrist_sample",None)
        if previous is None:
            self.wrist_ticks=delta[5]
        elif previous!=(sample[0],sample[1][5]):
            self.wrist_ticks+=tick_delta(sample[1][5],previous[1])*self.directions[5]
        self.wrist_sample=(sample[0],sample[1][5])
        delta[5]=self.wrist_ticks
        joints = [a+b*math.tau/TICKS for a,b in zip(self.reference,delta[:6])]
        # The seventh sensor is an encoder representing gripper travel.
        grip = .035*min(1.,max(0.,delta[6]/self.grip_span))
        return joints, grip

    def close(self):
        self.stop.set()
        self.thread.join(timeout=1.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM43")
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--seconds", type=float, default=2.)
    parser.add_argument("--calibrate", type=Path, help="save the current closed/stowed reference")
    args = parser.parse_args()
    bus = Bus(args.port,args.baud)
    complete = []
    deadline = time.monotonic()+args.seconds
    try:
        while time.monotonic() < deadline:
            readings = bus.sweep()
            if len(readings)==7:
                complete.append([readings[i] for i in IDS])
                print("positions",complete[-1],flush=True)
            else:
                print("partial",readings,flush=True)
            time.sleep(.04)
    finally:
        bus.close()
    if not complete:
        raise SystemExit("No complete seven-axis response")
    if args.calibrate:
        zero = complete[-1]
        previous=json.loads(args.calibrate.read_text(encoding="utf-8-sig")) if args.calibrate.is_file() else {}
        config = {"port":args.port,"baud":args.baud,"zero_ticks":zero,
                  "directions":previous.get("directions",[-1,-1,1,-1,1,-1,1]),
                  "grip_span_ticks":previous.get("grip_span_ticks",1470)}
        args.calibrate.write_text(json.dumps(config,indent=2)+"\n",encoding="utf-8")
        print("Reference saved",zero)


if __name__ == "__main__":
    main()
