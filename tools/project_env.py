"""Resolve the locally installed Unreal Editor without machine-specific paths."""
from pathlib import Path
import os
import winreg

ROOT=Path(__file__).resolve().parents[1]
PROJECT=ROOT/"ue/RMUe/RMUe.uproject"


def resolve_ue(explicit=None):
    candidates=[]
    for value in (explicit,os.environ.get("RM_UE_EDITOR")):
        if value:
            path=Path(value)
            candidates.append(path if path.suffix.lower()==".exe" else path/"Engine/Binaries/Win64/UnrealEditor.exe")
    for hive in (winreg.HKEY_LOCAL_MACHINE,winreg.HKEY_CURRENT_USER):
        try:
            with winreg.OpenKey(hive,r"SOFTWARE\EpicGames\Unreal Engine\5.7") as key:
                root=Path(winreg.QueryValueEx(key,"InstalledDirectory")[0])
                candidates.append(root/"Engine/Binaries/Win64/UnrealEditor.exe")
        except OSError:
            pass
    for drive in ("C:","D:","E:"):
        for root in (Path(drive+"/Program Files/Epic Games/UE_5.7"),
                     Path(drive+"/Epic Games/UE_5.7"),Path(drive+"/Epic Games/UE_5.7/UE_5.7")):
            candidates.append(root/"Engine/Binaries/Win64/UnrealEditor.exe")
    for path in candidates:
        if path.is_file():
            return path
    raise FileNotFoundError("UE 5.7 UnrealEditor.exe was not found; set RM_UE_EDITOR or pass --ue.")
