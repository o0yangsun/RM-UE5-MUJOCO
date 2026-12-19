# Architecture

The Windows launcher selects vehicle profiles, input mode, camera, opponent behavior and rendering quality. `config/vehicles.json` registers the V27 engineering robot and the supplied heavy 42 mm firing vehicle. Both use the same normal-load-bounded omni drive, with model-specific wheel radius, direction signs and local up axis.

The launcher starts a MuJoCo publisher at 125 Hz with two 4 ms physics steps per update. UE sends keyboard commands and arm targets to UDP 45101. MuJoCo sends a two-datagram RMP1 frame to UDP 45100. UE renders the poses and maintains the camera and HUD. Field mechanics, resource units, training grasp and drive forces are owned by MuJoCo.

The serial reader is read-only. Feetech ID 1–6 drive the arm. ID 7 is logged for diagnostics; G controls opening and closing. J1, J2, J4 and J6 use negative encoder direction signs for the calibrated controller. The physical zero reference and COM number remain local to each machine.

The V27 HTML firmware command limits, transformed by `CAD_FOLD_RAD + CAD_SIGN * q`, control J1–J5. J6 is explicitly continuous for training, both in MuJoCo and the UE keyboard controller; successive encoder samples accumulate wrap-safe increments. The original HTML's J6 firmware soft limit is ±90° relative to its folded pose.

| Joint | Simulation CAD angle, degrees |
| --- | --- |
| J1 | −137.51 to +137.51 |
| J2 | −60.32 to +62.86 |
| J3 | −1.83 to +152.86 |
| J4 | −179.91 to +179.91 |
| J5 | −40 to +40 |
| J6 | Continuous |

## Adding a vehicle

1. Add a profile in `config/vehicles.json` with the MJCF path, roles and layout adapter.
2. Add an appropriate MuJoCo controller and visual-body mapping if the vehicle differs from the existing arm_v8 layout.
3. Import the corresponding meshes into UE and bind the actors' RMUE tags in the arena map.
4. Verify the control ranges and world coordinate conventions before listing the profile as supported.

Both supplied vehicles are available in both roles. The heavy vehicle uses its own yaw and pitch input, seven visual body IDs within the existing vehicle ID block and a procedurally loaded mesh. For the firing player, twelve reusable projectile bodies occupy IDs 75–86. The fixed engineering-only scene retains its original 62 transmitted bodies; mixed vehicle configurations transmit their actual body counts.

## Verification

Run from repository root:

```powershell
python tools/bake_field.py
python verify/controller_checks.py
python verify/arm_alignment.py
python verify/resource_checks.py
python verify/assembly_checks.py
python verify/practice_checks.py
python verify/practice_loopback.py
python verify/core_clearance.py
python verify/heavy_checks.py
python tools/launcher.py --self-test
python tools/run_rm.py --trial
```

The V27 mathematical reference is stored in `config/arm_v27_reference.json`; an original reference HTML can also be passed to `verify/arm_alignment.py`.

## Technology core assembly

The 2027 rulebook section on energy-unit assembly requires insertion, translation, P flip, Q alignment and confirmation according to level. The video demonstrates the same sequence. The training core uses a 150 mm lift and +30° Q goal as previously requested. The carriage and two rotation axes are MuJoCo joints. A hollow cell must approach the correct end of the pin and reach near the full 100 mm nominal insertion with radial and angular clearance before the seat constraint can activate. The CAD pin lip permits a 95 mm acceptance threshold. The seated cell transfers force and torque to the unlocked mechanism axes; internal pin/socket contact is disabled only while retained. A sustained outward load of over 10 N releases the mount. Confirming with C requires the gripper released and the selected level's measured stages complete, including Q alignment dwell. The unit is recovered and counted once. Both sides have independent states. Early confirmation has a one-second retry delay. Shift+U remains a no-score mechanism preview.

P gives a reusable unit centered at the shaft, with either socket orientation and a temporary grasp constraint; opening G releases it. Original rack cells participate in the same seat detection once removed. The fixtures' mass, collision geometry, retention and operator interaction are training approximations. Level 4 synchronization, card detection and referee rewards are not implemented.

## Heavy vehicle

`assets/heavy/source.urdf` contains the provided link tree. `tools/import_heavy.py` can regenerate the reduced STL meshes and collision MJCF from the original ZIP (requires `fast-simplification`). The input URDF exported both rear tires approximately 436 mm off their joint centers, so the reduction aligns each tire mesh and inertial center to its own wheel plane. `heavy.xml` retains the CAD link transforms, full inertias and turret axes. The base visual preserves the CAD bounds at about 210,000 triangles, down from 1.84 million. `tools/bake_heavy.py` emits indexed vertex and normal data, sharing vertices within smooth face directions and preserving panel creases. The site on the barrel face defines the physical muzzle direction; the shooter camera follows `Link_pitch`. The firing physics uses a 2 ms timestep at the existing 125 Hz publisher rate. Projectiles have 42 mm diameter and 41 g simulated mass, travel at 16 m/s relative to the muzzle, and count first contact with the opposing robot. The min/max elevation and firing parameters are training estimates pending real vehicle measurements. Opponent patrol does not autonomously fire.
