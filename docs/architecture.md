# Architecture

The Windows launcher selects vehicle profiles, input mode, camera, opponent behavior and rendering quality. `config/vehicles.json` registers the supported vehicle models. The current adapter is the V27 engineering robot with four omni wheels, six position-controlled arm joints and opposing finger joints.

The launcher starts a MuJoCo publisher at 125 Hz with two 4 ms physics steps per update. UE sends keyboard commands and arm targets to UDP 45101. MuJoCo sends a two-datagram RMP1 frame to UDP 45100. UE renders the poses and maintains the camera and HUD. Field mechanics, resource units, training grasp and drive forces are owned by MuJoCo.

The serial reader is read-only. Feetech ID 1–6 drive the arm. ID 7 is logged for diagnostics; G controls opening and closing. J1, J2, J4 and J6 use negative encoder direction signs for the calibrated controller. The physical zero reference and COM number remain local to each machine.

## Adding a vehicle

1. Add a profile in `config/vehicles.json` with the MJCF path, roles and layout adapter.
2. Add an appropriate MuJoCo controller and visual-body mapping if the vehicle differs from the existing arm_v8 layout.
3. Import the corresponding meshes into UE and bind the actors' RMUE tags in the arena map.
4. Verify the control ranges and world coordinate conventions before listing the profile as supported.

The launcher currently exposes the supplied engineering vehicle for both roles. A vehicle with distinct actuator or mesh topology requires the corresponding adapter and UE bindings.

## Verification

Run from repository root:

```powershell
python tools/bake_field.py
python verify/controller_checks.py
python verify/arm_alignment.py
python verify/resource_checks.py
python verify/practice_checks.py
python verify/practice_loopback.py
python verify/core_clearance.py
python tools/launcher.py --self-test
python tools/run_rm.py --trial
```

The V27 mathematical reference is stored in `config/arm_v27_reference.json`; an original reference HTML can also be passed to `verify/arm_alignment.py`.

The field collision and training grasp are simplified. P gives a reusable energy unit centered at the shaft, with a temporary grasp constraint; opening G releases it under gravity. The two core levels use a 150 mm training lift, and the third level adds a 90-degree P flip and 30-degree disk-axis Q sweep. Fully physical insertion and referee-system validation remain future work.
