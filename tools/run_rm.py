"""Launch the RMUC field simulation and stop its publisher when UE closes."""
import argparse
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import tempfile
import time
from project_env import ROOT,PROJECT,resolve_ue
sys.path.insert(0,str(ROOT/"bridge"))
from vehicle_profiles import resolve_vehicle
from review import render
from datetime import datetime


def verify_drive_sample(log):
    sample=re.search(r"drive sample watts=([\d.]+) buffer=([\d.]+) cap=([\d.]+) state=(\d+)",log)
    if sample:
        watts,buffer,cap=map(float,sample.groups()[:3])
        if watts>0 and 0<buffer<=60 and 0<cap<100 and int(sample[4])&1:
            print("PASS UE",sample.group())
            return
    raise RuntimeError("UE trial did not receive valid power telemetry during acceleration")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trial",action="store_true",help="run an instrumented UE session and exit")
    parser.add_argument("--fast",action="store_true",help="use direct lighting, lighter shadows and 66 percent render scale")
    parser.add_argument("--profile",action="store_true",help="show UE CPU and GPU timings in the game window")
    parser.add_argument("--controller", action="store_true", help="read the calibrated Feetech controller")
    parser.add_argument("--controller-config",type=Path,default=ROOT/"bridge/controller.json")
    parser.add_argument("--ue",type=Path)
    parser.add_argument("--player-vehicle",default="engineer_v27")
    parser.add_argument("--opponent-vehicle",default="engineer_v27")
    parser.add_argument("--drill",choices=("free","store","assemble","hits"),default="free")
    parser.add_argument("--opponent-mode",choices=("patrol","stationary","sparring"),default="patrol")
    parser.add_argument("--competition",action="store_true",help="use rulebook core difficulty unlocks")
    parser.add_argument("--camera",choices=("stereo","chase"),default="stereo")
    parser.add_argument("--skip-intro",action="store_true")
    args = parser.parse_args()
    player,_=resolve_vehicle(args.player_vehicle,"player")
    rival,_=resolve_vehicle(args.opponent_vehicle,"opponent")
    heavy=player["layout"]=="heavy_42mm"
    rival_heavy=rival["layout"]=="heavy_42mm"
    if args.drill!="free" and heavy!=(args.drill=="hits"):
        parser.error("Incompatible drill and player vehicle")
    if heavy and args.controller:
        parser.error("The heavy vehicle uses keyboard/mouse aiming; select the engineering robot for the Feetech arm controller.")
    UE=resolve_ue(args.ue)
    if args.controller and not args.controller_config.is_file():
        parser.error("Controller calibration missing. Copy bridge/controller.example.json or calibrate with bridge/feetech_input.py.")
    field=ROOT/"ue/RMUe/Content/RMTraining/field25.bin"
    if not field.is_file() or field.open("rb").read(4)!=b"\xc6\x09\x00\x00" or field.stat().st_mtime<(ROOT/"tools/bake_field.py").stat().st_mtime:
        subprocess.run([sys.executable,"-B",ROOT/"tools/bake_field.py"],cwd=ROOT,check=True)
    if not (field.parent/"armor_plate.bin").is_file() or not (field.parent/"heavy_vehicle.bin").is_file():
        subprocess.run([sys.executable,"-B",ROOT/"tools/bake_heavy.py"],cwd=ROOT,check=True)
    settings = ("r.ScreenPercentage 66,r.ShadowQuality 2,r.Shadow.MaxResolution 1024,r.DynamicGlobalIlluminationMethod 0,"
                "r.ReflectionMethod 0,r.SSR.Quality 0,r.Shadow.Virtual.Enable 0" if args.fast
                else "r.ScreenPercentage 80,r.ShadowQuality 3")
    if args.profile:
        settings += ",stat unit"
    for path in [UE, PROJECT]:
        if not path.is_file():
            raise FileNotFoundError(path)
    for port in (45100, 45101):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            try:
                probe.bind(("0.0.0.0", port))
            except OSError as exc:
                print(f"UDP {port} unavailable. Check existing RMUE.Host / mj_publisher. {exc}")
                return 1

    env = os.environ.copy()
    if Path("D:/UE/DDC").is_dir():
        env.setdefault("UE-LocalDataCachePath","D:/UE/DDC")
        env.setdefault("UE-SharedDataCachePath","D:/UE/DDC/Shared")
    with tempfile.TemporaryDirectory(prefix="rmue-") as work:
        samples=Path(work)/"match.jsonl"
        ready = Path(work) / "bodies.json"
        pub = subprocess.Popen([
            sys.executable, "-B", "-X", "utf8", "-u", ROOT / "bridge/mj_publisher.py",
            "--practice","--review",samples,
            "--hz", "125", "--control-port", "45101", "--manifest", ready,
            "--player-vehicle",args.player_vehicle,"--opponent-vehicle",args.opponent_vehicle,
            "--opponent-mode",args.opponent_mode,"--drill",args.drill,
            *(["--competition"] if args.competition else []),
            *(["--controller-config",args.controller_config] if args.controller else []),
        ], cwd=work)
        try:
            deadline = time.monotonic() + 120
            while not ready.exists():
                if pub.poll() is not None:
                    return pub.returncode or 1
                if time.monotonic() > deadline:
                    raise TimeoutError("MuJoCo did not load the arena within 120 seconds")
                time.sleep(0.1)
            print("WASD move, Shift boost, Q/E rotate, V stereo/chase/observer, M field, Tab side, B armor, F core, Shift+F level, C confirm assembly, Shift+U preview, U release, P training cell, Enter start, T reset. Close game to stop.")
            if heavy:
                print("Heavy vehicle: move mouse to aim, RMB precision mode; LMB fire 42 mm; 1/2 + brackets adjust turret; H center turret.")
            elif args.controller:
                print("Feetech control: six arm axes; G opens/closes gripper. J7 is read only.")
            else:
                print("Keyboard arm: 1-6 select, [ ] adjust, G grip, H home.")
            game = subprocess.Popen([
                UE, PROJECT, "/Game/Maps/Arena", "-game", "-RMTraining", "-windowed", "-ResX=1280", "-ResY=720",
                *(["-RMTrial"] if args.trial else []),
                *([] if args.skip_intro else ["-RMIntro"]),
                *(["-RMChase"] if args.camera=="chase" else []),
                *(["-RMPlayerHeavy"] if heavy else []),
                *(["-RMOpponentHeavy"] if rival_heavy else []),
                f"-ExecCmds=t.MaxFPS {45 if args.fast else 60},r.VSync 0," + settings + ",r.GenerateMeshDistanceFields,r.ReflectionMethod",
            ], cwd=ROOT, env=env)
            stop_trial = time.monotonic() + 180
            while game.poll() is None:
                if args.trial and time.monotonic()>stop_trial:
                    game.terminate()
                    game.wait()
                    raise TimeoutError("Trial did not exit in 180 seconds")
                if pub.poll() is not None:
                    print("Publisher stopped. Close the game before restarting.")
                    return pub.returncode or 1
                time.sleep(0.5)
            if args.trial and game.returncode == 0:
                log = (PROJECT.parent / "Saved/Logs/RMUe.log").read_text(encoding="utf-8",errors="replace")
                if heavy and args.competition:
                    task=3 if args.drill=="hits" else 0
                    if "ordered ammo wait=" not in log or f"competition ammo=9 shot=1 drill={task}" not in log:
                        raise RuntimeError("Competition purchase, shot or drill telemetry missing")
                    print("PASS UE order, delayed delivery, shot and drill telemetry")
                    return 0
                if heavy:
                    if any(item not in log for item in ("heavy groups=7 offset=0", "heavy trial shot=", "lamps=76", "signal surfaces=92 materials=5", "core lamp trial READY", "core sync trial READY")):
                        raise RuntimeError("Heavy vehicle UE trial did not validate its model and firing")
                    if rival_heavy and "heavy groups=7 offset=21" not in log:
                        raise RuntimeError("Heavy opponent model was not loaded")
                    print("PASS UE heavy vehicle model, turret and 42 mm projectile")
                    return 0
                expected=66 if rival_heavy else 62
                checks = ("field groups=33", "lamps=76", "field Open flags=", "field Taken flags=",
                          "field Extended flags=", f"arm=100 bodies={expected}", "field RedBase flags=",
                          "field Lift2 flags=", "field Lift flags=", "field Flip flags=", "field Rotate flags=",
                          "field GripCell flags=", "field DropCell flags=", "300 frames p50=")
                if not args.skip_intro:
                    checks+=("intro completed",)
                if any(x not in log for x in checks) or "Failed to compile Material /Game/RMTraining" in log:
                    raise RuntimeError("UE trial failed. Inspect ue/RMUe/Saved/Logs/RMUe.log")
                def grip_sample(name,held):
                    for line in log.splitlines():
                        if f"field {name} " in line and "training=" in line:
                            state=int(line.split("training=")[1].split()[0])
                            return (state&7)==(3 if held else 1) and (not held or (state>>5)&255)
                    return False
                if not (grip_sample("GripCell",True) and grip_sample("DropCell",False)):
                    raise RuntimeError("UE trial did not observe both training grasp and release")
                verify_drive_sample(log)
                print(f"PASS UE RMUC field, {expected} bodies, corrected core and reusable training cell")
            return game.returncode
        finally:
            if pub.poll() is None:
                pub.terminate()
                pub.wait()
            output=ROOT/"reports"/datetime.now().strftime("RM-%Y%m%d-%H%M%S-%f.html")
            try:
                if render(samples,output):
                    print("Review saved",output)
            except OSError as exc:
                print("Could not save review",exc,file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
