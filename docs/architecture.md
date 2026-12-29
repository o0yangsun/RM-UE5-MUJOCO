# Architecture

The Windows launcher selects vehicle profiles, input mode, camera, opponent behavior and rendering quality. `config/vehicles.json` registers the V27 engineering robot and the supplied heavy 42 mm firing vehicle. Both use a four-motor Mecanum approximation with model-specific wheel radii, direction signs, acceleration limits and local up axes.

The launcher starts a MuJoCo publisher at 125 Hz with two 4 ms physics steps per update. While a projectile is in flight or a training cell is held, it uses four 2 ms steps, with contact inspection after each step during projectile flight. UE sends keyboard commands and arm targets to UDP 45101. MuJoCo sends chunked RMUE frames to UDP 45100, including referee records 100–120 (HP, combat statistics, core angles, revival progress, synchronization timers, insertion alignment and chassis power). UE renders the poses and maintains the camera and HUD. Field mechanics, resource units, training grasp, damage and drive forces are owned by MuJoCo. Unchanged actor transforms are skipped and control-zone samples are accumulated at 20 Hz.

The serial reader is read-only. Feetech ID 1–6 drive the arm. ID 7 is logged for diagnostics; G controls opening and closing. J1, J2, J4 and J6 use negative encoder direction signs for the calibrated controller. The physical zero reference and COM number remain local to each machine.

The V27 HTML firmware command limits, transformed by `CAD_FOLD_RAD + CAD_SIGN * q`, control J1–J4. J5 extends to ±90° with a target slew limit for stable grasps. J6 is explicitly continuous for training, both in MuJoCo and the UE keyboard controller; successive encoder samples accumulate wrap-safe increments. The original HTML's J6 firmware soft limit is ±90° relative to its folded pose.

| Joint | Simulation CAD angle, degrees |
| --- | --- |
| J1 | −137.51 to +137.51 |
| J2 | −60.32 to +62.86 |
| J3 | −1.83 to +152.86 |
| J4 | −179.91 to +179.91 |
| J5 | −90 to +90 |
| J6 | Continuous |

## Chassis and power

`bridge/chassis.py` converts the wheel servos to torque motors when a practice round starts. At each control tick it reads the last solved normal forces and calculates a load-weighted contact point for each tire. Wheel slip along the roller's driven direction produces a shear force limited by the surface friction and wheel load. The force and corresponding moment act on the wheel. This approximates the rollers without simulating individual roller bearings. A low-speed brake holds position within 30 mm. The heavy vehicle uses reduced yaw shear for stability with its freely rotating turret.

The estimated chassis load in watts is `3 + sum(max(0, torque * speed) / 0.82 + 2.2 * torque²)` with wheel torque in N·m and angular speed in rad/s. The training capacitor uses 4 F, a 24 V maximum and a 12 V converter cutoff, giving 864 J of usable energy. Charging draws up to 26 W once the referee buffer is full. The converter supplies up to 125 W on discharge, with 92% efficiency in each direction. Braking does not regenerate energy. These are simulation assumptions pending measurements.

Each car integrates its own meter in simulation time, splitting control intervals at exact 100 ms boundaries. The 60 J buffer integrates the difference between the referee limit and metered power. Depletion removes motor torque for five seconds. Contact and inertia continue during cutoff. Paid revival doubles the 50 W limit for four seconds.

Records 114 and 115 encode player and opponent input watts, buffer joules and usable capacitor percent in the decoded UE position fields. Bit 0 marks a valid record. Bits 1–4 indicate sprint, charge, discharge and power bonus. Bits 5–10 contain remaining cutoff time in tenths of a second. Bits 11–13 indicate tipped, recovery active and drive disabled. Input bit 21 requests a training-only recovery force and torque after a 0.7 s hold.

## Match telemetry, drills and review

Input bits 22 and 23 request an ammunition purchase and remote healing on a rising edge. The launcher keeps open practice separate from competition purchases. The installed 42 mm launcher uses a 16.5 m/s ceiling. Its speed lock, persistent lock and thermal lock are independent. The 500 heat boundary follows figure 5-1 in the 2027 rulebook. A round reset clears persistent locks.

| Record | Decoded position fields | Flags after bit 0 |
| --- | --- | --- |
| 102–103 | Shots, hits, heat | Thermal lock, persistent lock, then overspeed lock tenths |
| 116–117 | Remaining allowance, ammo delay, healing delay | Local shop, out of combat, then cumulative purchases |
| 118–119 | Defense percent, reserve shots, extra cooling | Active location index |
| 120, optional | Task elapsed seconds, budget seconds, progress | Task index in bits 1–2 and lifecycle state in bits 3–4 |

`--opponent-mode sparring` adds movement and retreat within a bounded lane. Select `--drill store` or `--drill assemble` for the engineer and `--drill hits` for heavy. A drill freezes its outcome at completion or timeout. The referee continues to run until the end of the match. Control points and buff positions are approximate. The arena does not emulate every RFID card.

The launcher writes a temporary numeric trace at 10 Hz and generates a standalone interactive HTML in `reports/` after the game closes. T starts another round inside the same report. A partial last line can be discarded safely. These are local trajectory and status snapshots, so a short transient between samples may be absent.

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
python verify/chassis_checks.py
python verify/handling_checks.py
python verify/practice_loopback.py
python verify/core_clearance.py
python verify/heavy_checks.py
python verify/match_checks.py
python verify/opponent_checks.py
python verify/drill_checks.py
python verify/performance.py
python verify/sync_checks.py
python verify/arm_exchange.py
python tools/launcher.py --self-test
python tools/run_rm.py --trial
python tools/run_rm.py --trial --fast --skip-intro --competition --player-vehicle heavy_42mm --opponent-mode sparring --drill hits
```

The V27 mathematical reference is stored in `config/arm_v27_reference.json`; an original reference HTML can also be passed to `verify/arm_alignment.py`.

## Technology core assembly

The 2027 rulebook section on energy-unit assembly requires insertion, translation, P flip, Q alignment and confirmation according to level. The video demonstrates the same sequence. The training core uses a 150 mm lift and +30° Q goal as previously requested. The carriage and two rotation axes are MuJoCo joints. A hollow cell must approach the correct end of the pin and reach near the full 100 mm nominal insertion with radial and angular clearance before the seat constraint can activate. The CAD pin lip permits a 95 mm acceptance threshold. The seated cell transfers force and torque to the unlocked mechanism axes; internal pin/socket contact is disabled only while retained. A sustained outward load of over 10 N releases the mount. Confirming with C requires the gripper released and the selected level's measured stages complete, including Q alignment dwell. The unit is recovered and counted once. Both sides have independent states. Early confirmation has a one-second retry delay. Shift+U remains a no-score mechanism preview.

P initializes a reusable free unit with the wrist velocity and a random socket orientation. MuJoCo solves the six-dimensional pad contacts using an elliptic friction cone and a higher impedance ratio during manipulation. Only Shift+P enables the optional wrist weld. Opening G releases the support as the fingers separate. Holding K lowers the closing actuator limit from 40 N to 5 N per finger. The contact force displayed on the HUD also includes dynamic loads and can exceed this limit.

`bridge/cell_handling.py` reads solved contacts on all 13 units. Two waist contacts on the same unit are required for a physical grip. Each side must carry more than 0.3 N. A 32 ms grace period suppresses brief contact chatter. Tray detection requires direct support contact, position and near-vertical alignment, with 48 ms debounce. The two tray floors and upright guides move with their original V27 links. The vehicle retains a separate terrain-only envelope for stability on slopes.

Frame body 74 encodes visibility in bit 0, any held unit in bit 1, assistance in bit 2, left/right occupancy in bits 3 and 4, the smaller pad normal force in N in bits 5–12 and light mode in bit 13. RMC2 command bit 20 selects light grip. The manual mode keeps normal contact active through release. The end cap has lower friction and the socket mouth uses stepped lead-in rings of 31, 29 and 27 mm radius before the 26 mm bore.

Original rack cells participate in the same seat detection once removed. The opening has a 26 mm collision bore radius and a slightly wider mouth, with a rounded pin lead-in. The engineer wrist retains its detailed CAD collision boxes instead of filling the hollow camera bracket with one box. A nearby socket or an assembled cell uses 2 ms integration. The fixtures' mass, collision geometry, retention and operator interaction are training approximations. The 36 fan segments per side, side bars and pin ring use the rulebook table 5-13 patterns. They follow the actual core and mount transforms.

L4 places the other core on the selected side, sets independent Q targets and runs a synchronization state machine. Each socket has separate insertion, translation, P and Q measurements. The deadline starts when both arms reach their target poses. Insertion, lift, Q alignment and confirmation must be completed on both sides within their respective five-second windows and the overall 45-second window. A reward is recorded only once after both measured poses are confirmed. The competition option enables the time and prerequisite unlock rules and uses the 100 mm rulebook lift. Free training retains the 150 mm lift. Physical referee cards and visual tag recognition are represented by proximity to approximate field zones.

## Heavy vehicle

`assets/heavy/source.urdf` contains the provided link tree. `tools/import_heavy.py` can regenerate the reduced STL meshes and collision MJCF from the original ZIP (requires `fast-simplification`). The input URDF exported both rear tires approximately 436 mm off their joint centers, so the reduction aligns each tire mesh and inertial center to its own wheel plane. `heavy.xml` retains the CAD link transforms, full inertias and turret axes. `tools/extract_armor.py` separates the four real CAD armor modules, stores their meshes in `assets/heavy/armor/`, and `tools/bake_heavy.py` excludes them from the chassis output. UE attaches them independently with numbered faces and dynamic lamp strips. The heavy hit boxes follow the actual inclined faces. The engineer uses the same plate geometry with estimated mounts. `tools/bake_heavy.py` and `tools/bake_field.py` emit indexed vertex and normal data, sharing vertices within smooth face directions and preserving panel creases. Projectiles have 42 mm diameter and 41 g simulated mass and travel at 16 m/s relative to the muzzle. A contact with an active enemy armor face must exceed 8 m/s normal relative velocity to cause 200 damage, subject to a 200 ms debounce per plate. Opponent patrol aims and fires at opposing armor when the round is running. `bridge/combat.py` maintains hit points, heat, damage, revival progress, weakness, invulnerability, coins, control points, base protection, assembly rewards and match result. The training referee models the installed firing module and two vehicles, including terrain proximity as a substitute for gain-point cards. A full multi-robot referee network and physical RFID readers remain extensions.

## Dual-vehicle performance check

Run `python verify/performance.py` from the repository root. After 125 warmup ticks, each scenario measures 625 ticks with active projectiles and a moving opponent. Samples include physics, controls, pose extraction and packet encoding. They exclude disk recording, socket I/O, sleeping and UE rendering. The script reports mean, median, p95, p99 and the count above the 8 ms budget. Compare runs at the same power setting and background load.

The wheel, gripper and projectile handlers preselect relevant geometry pairs before evaluating contacts. The filter preserves solver order and original contact IDs. The full self-check also exercises pickup, both storage trays, force-driven insertion, dual assembly and physical projectile impacts. The heavy competition UE trial separately verifies ordering, delivery, firing and drill state through the actual UDP bridge.
