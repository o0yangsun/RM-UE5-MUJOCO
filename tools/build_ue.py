"""Compile the Unreal Editor target using the installed UE 5.7 SDK."""
import argparse
import subprocess
from project_env import resolve_ue,PROJECT

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--ue")
    args=parser.parse_args()
    build=resolve_ue(args.ue).parents[2]/"Build/BatchFiles/Build.bat"
    return subprocess.call([str(build),"RMUeEditor","Win64","Development",
                            f"-Project={PROJECT}","-WaitMutex","-FromMsBuild","-MaxParallelActions=2"])

if __name__=="__main__":
    raise SystemExit(main())
