# MapleSim desktop simulation

The desktop robot uses the same command scheduler, Xbox bindings, aiming equations, PathPlanner autos, and Phoenix velocity feedback as the real robot. MapleSim supplies the swerve chassis/field physics, fuel pickup, ballistic fuel, hub scoring, and recycled missed/scored fuel. AdvantageScope is a viewer, not the physics engine; AdvantageKit is not required.

## Start the simulation

Use **Java 17** (the JDK bundled with WPILib 2026). On this Mac, the system Java is Java 26, so run:

```bash
export JAVA_HOME="$HOME/wpilib/2026/jdk"
export PATH="$JAVA_HOME/bin:$PATH"
./gradlew simulateJava
```

Alternatively launch **WPILib: Simulate Robot Code on Desktop** in VS Code. Select **Sim GUI** when prompted. No API keys, `.env`, connected roboRIO, or Limelights are required. Do not use the deploy task for desktop simulation.

In the simulation GUI:

1. Assign an Xbox controller to joystick **0** (driver). Optional operator/testing controllers use **1** and **2**.
2. Set the Driver Station alliance/station. Blue 1 is provided as an initial fallback; switch to Red to test red-alliance controls and mirrored autos.
3. Enable **Teleoperated** to drive. The starting pose is `(2.0, 4.034, 180 degrees)` in blue-origin field coordinates, with five preloaded fuel. The intake is on the front; the shooter fires out the rear.
4. To test autonomous, disable, select a real auto under **SmartDashboard / Auto Mode**, then enable **Autonomous**. **None** is the safe default. Auto start resets field fuel/inventory; PathPlanner sets the robot start pose for autos configured to reset odometry. Teleop preserves fuel left from auto.

A joystick may also be emulated using the Sim GUI keyboard joystick controls. Check its axis/button assignments against the controller mappings below.

## AdvantageScope setup

The installed AdvantageScope assets include **2026 Field**, **2026 KitBot**, and **Fuel**.

1. Launch AdvantageScope.
2. Choose **File → Import Layout…** and open [`advantagescope-simulation.json`](advantagescope-simulation.json). It uses the installed AdvantageScope **26.0.2** layout format; other versions may show a compatibility warning.
3. Set the live source to **NetworkTables 4** with address **127.0.0.1** (the default NT4 port is **5810**), then **File → Connect to Robot**. The robot simulator must be running.
4. Open **MapleSim 2026**. The layout draws the kitbot plus field/airborne fuel and held fuel. It uses blue-origin coordinates; do not manually mirror blue-origin pose topics when changing the DS alliance.

Manual setup if the layout is incompatible with another AdvantageScope version:

- Add a **3D Field** tab and select **2026 Field**.
- Drag `MapleSim/GroundTruthPose` into **Poses**, select **Robot**, and choose **2026 KitBot**.
- Drag `MapleSim/Fuel` and `MapleSim/HeldFuel` into **Poses**; select **Game Piece / Fuel** for each.
- Optionally add `DriveState/Pose` as a ghost/second robot to compare the estimator to physics ground truth.
- Optionally add the goal poses as axes/markers to inspect aim compensation.

The supplied layout does not change your global AdvantageScope preferences or connect automatically. A kitbot is only a placeholder mesh: the simulation remains a **swerve** robot with this codebase's mechanisms, not a differential-drive kitbot.

### Published geometry

All poses use WPILib geometry structs, meters, and the blue field origin. AdvantageScope displays them below `NT:`; it may show the leading slash in its full key.

| NetworkTables topic | Type | Meaning |
| --- | --- | --- |
| `MapleSim/GroundTruthPose` | `Pose2d` | Actual chassis pose from physics |
| `DriveState/Pose` | `Pose2d` | Phoenix odometry/vision estimate |
| `MapleSim/Fuel` | `Pose3d[]` | All arena fuel, including airborne fuel and outpost fuel; no ten-piece display cap |
| `MapleSim/HeldFuel` | `Pose3d[]` | Held fuel in approximate hopper positions, field-relative |
| `MapleSim/Components` | `Pose3d[]` | Robot-relative intake (index 0) and hood/shooter (index 1) |
| `MapleSim/ShooterPose` | `Pose3d` | Field-relative muzzle pose/pitch, suitable for axes visualization |
| `MapleSim/Goal` | `Pose2d` | Current hub or passing goal |
| `MapleSim/MovingGoal` | `Pose2d` | Velocity-compensated virtual target used by shoot-on-move |
| `DriveState/ModuleStates`, `DriveState/ModuleTargets` | `SwerveModuleState[]` | Actual/commanded module state |

**Changing models later:** select a different model on the robot source in AdvantageScope. No Java changes are needed for the chassis mesh. The stock 2026 KitBot asset has **no articulated components**. To animate intake/hood later, import your own AdvantageScope robot asset with two components in the published order and attach `MapleSim/Components` as the robot's **Component** child. Match component origins and transforms to your CAD; the present transforms are placeholders, not CAD-calibrated poses. Change physical geometry separately in `Constants.SimConstants` and the drivetrain's `initializeSimulation()`.

## Existing controls

| Controller | Input | Action |
| --- | --- | --- |
| Driver (0) | Left stick / right X | Translation / rotation |
| Driver | Left trigger | Deploy intake and collect fuel |
| Driver | POV down / up | Deploy / retract intake |
| Driver | Right bumper | Stationary automatic aim and shoot |
| Driver | Right trigger + left stick | Shoot on the move with velocity-compensated aim |
| Driver | X / Y | Close / corner preset shot |
| Driver | A / B | Swerve brake / reseed field-centric heading |
| Driver | Left bumper | Tower alignment |
| Operator (1) | Left bumper | Outtake (reverse intake/hopper) |
| Operator | A / X / Y | Close / corner / passing shot |
| Operator | B | Reverse shooter/hopper |
| Testing (2) | Right trigger / bumper | 50 RPS / tunable shot |
| Testing | POV up / down | Increase / decrease tuner RPS |
| Testing | Y / A | Hood power up / down (simulation-only) |
| Testing | POV right / left | Hood position step up / down (simulation-only) |

The real hood hardware remains commented out. Active auto-shoot commands currently do **not** command a hood angle; they retain the fixed baseline pitch unless a hood testing control moves it. The unused hood-specific command classes are not automatically bound or enabled.

## Desktop controls and telemetry

These are under `SmartDashboard/Sim` in NetworkTables and the Sim GUI dashboard tools:

| Entry | Default | Behavior |
| --- | --- | --- |
| `ResetField` | false | Set true **while disabled** to restore field, scores, mechanisms, inventory and starting pose; automatically clears |
| `ReloadFuel` | false | Fill held inventory to capacity for practice; automatically clears; deliberately adds practice fuel |
| `PreloadedFuel` | 5 | Clamped to capacity when the next reset/auto start occurs |
| `VisionEnabled` | true | Enable approximate delayed/noisy Limelight pose packets |
| `RunHubClock` | false | False keeps both hubs active for practice; true enables MapleSim's alternating-hub clock |
| `ShotsFired`, `FuelHeld` | numbers | Inventory/feed counters |
| `BlueScore`, `RedScore` | numbers | MapleSim hub scores |
| `HopperFeeding` | boolean | Forward hopper feed enabled |
| `Intake/*`, `Hopper/*`, `Hood/*` | telemetry | Deployment, mechanism sensor response and hood limits |
| `StationaryAligned`, `MovingAligned` | booleans | Existing aim command readiness |

Fuel is only collected with inward rollers and a sufficiently deployed intake. Shooting requires held fuel, forward hopper feed, sufficient **measured** wheel speed, and the configured shot cadence. Spinning wheels alone do not consume inventory. Missed fuel returns to the floor; scored fuel is handled by MapleSim's hubs. Outtake releases fuel in front of the intake.

## Model assumptions and limitations

Tune the simulation-only block in [`Constants.java`](../src/main/java/frc/robot/Constants.java), not real gains, to improve the model:

- **Shooter:** three voltage-driven flywheel models feed rotor position/velocity into the real Phoenix signals. Their steady-state kV/kS match the existing controller calibration, with approximate rotor inertia. Fuel exit speed is measured RPS × `kLaunchSpeedPerRps`; fixed baseline pitch, launch height, rear offset and shot interval are configurable. No code steers a projectile toward its goal or fabricates a hit. The starting blue shot is covered by a scoring test; this is **not** a validated ballistic calibration at every distance/preset/speed. MapleSim 0.4 uses its own gravity/goal collision model. Your empirical RPS and time-of-flight regressions may disagree with these simplified ballistics, particularly for passing and shoot-on-move.
- **Moving shots:** physics truth supplies translational velocity and `omega × muzzle offset` at release. The unchanged aiming code uses estimated robot motion. Inspect misses and retune measured physical constants before changing real shot regressions.
- **Intake/lift:** pickup uses MapleSim contact detection. Lift travel is a finite-speed clamped approximation of the existing timed commands; it is not a gravity/gearbox/limit-switch arm model. Roller response is slew-limited. Capacity defaults to the pre-existing five-fuel assumption; change it to your measured capacity.
- **Hopper:** motors have voltage-driven sensor response; inventory is a single pool with a fixed feed cadence, not individual conveyor positions or jam simulation. Shooter loading per ball and mechanism contributions to battery sag are not modeled.
- **Hood:** simulation-only bounded motion changes launch pitch. No hood motor/DIO is created or enabled on the real robot.
- **Vision:** the official 2026 welded AprilTag layout, approximate camera yaw/FOV/range, deterministic noise, 30 Hz sampling and ~40 ms latency produce the existing Limelight NT entries. The normal `LimelightHelpers`/fusion path consumes them. This does not simulate images, occlusion, tag-face visibility, pitch/extrinsics, or real MegaTag processing. Measure camera transforms before treating this as a vision-accuracy test.
- **Field:** chassis mass, bumpers and friction are approximate. MapleSim 0.4.0-beta is planar. Bumps are passable by default so bump autos are not blocked by full-height 2D walls, but chassis height, ramp climbing, pitching, trench-height clearance and 3D projectile/field collisions are not physically modeled. `kBlockBumps=true` makes the library's ramp regions impassable instead.
- **Performance:** efficiency mode reduces the number of spawned fuel for CPU cost; every simulated fuel is still published. Disable `kEfficiencyMode` for the larger field layout if the computer can sustain the load. Startup/warmup can produce a 20 ms loop-overrun warning.
- **Alliance:** blue is the fallback. Red field targets and PathPlanner mirroring follow the simulated DS. The extra red-alliance PI in existing aim commands compensates CTRE's operator-perspective heading request and is intentionally retained.

Two existing command defects exposed by simulation were also corrected: stationary aim now continues updating after reaching its heading (rather than creating an unscheduled brake command), and shoot commands stop the hopper when their readiness condition becomes false. These corrections also apply on real hardware; review them before deployment. No shot regressions, real motor current limits, or real hood enablement were changed.

## Validation

```bash
./gradlew build
./gradlew test --rerun-tasks
```

`SimulationIntegrationTest` launches the actual `TimedRobot.startCompetition()` loop headlessly and supplies simulated DS/Xbox packets. It checks:

- full fuel/held-fuel NetworkTables geometry;
- Phoenix flywheel spin-up and existing manual shoot bindings;
- feed stops when the hopper stops, even during flywheel coast-down;
- disabled field/inventory reset;
- stationary auto-aim, shooting and an actual blue-hub score;
- translation while running shoot-on-move;
- contact-based deployed intake pickup and operator outtake;
- selection/start/movement of `CenterDepotNew` autonomous;
- rear muzzle geometry and linear/angular launch momentum.

This does not validate every autonomous path, red-alliance aim, every shooting distance, or visual rendering in AdvantageScope. The layout format and model names were checked against the installed viewer; the imported layout still needs a visual check in the GUI. Occasional Phoenix stale-signal warnings can occur during desktop startup/shutdown; persistent warnings, loop overruns, or a pose estimate separating dramatically from ground truth need investigation rather than being ignored.

## Troubleshooting

- **Gradle fails before compiling:** check `java -version`; use WPILib's Java 17 instead of the system Java 26.
- **Nothing moves:** enable Teleoperated/Autonomous in the Sim GUI and assign the controller to the correct joystick port.
- **No robot/fuel in AdvantageScope:** connect via NT4 to `127.0.0.1`, confirm the `MapleSim` topics update, and import the supplied layout or use the manual topic mappings. Ensure current 2026 assets are available.
- **Intake runs but does not collect:** deploy the intake, make contact with the intake side, and check capacity/deployment telemetry. Preloads start full, so shoot or set `PreloadedFuel=0` and reset first.
- **Aim selects a passing target:** this is existing zone logic. Blue hub shooting is selected below X=4.1; red hub shooting above X=11.5. Watch `MapleSim/Goal` and `SmartDashboard/Zone/Current`.
- **Wheels spin but no shot:** check held fuel, measured `Shooter Power`, hopper readiness, and aim readiness. This is intentional feed gating, not just an animation tied to wheel speed.
- **An auto appears to collide/stall:** check its path against the 2D field, robot size and selected bump-collider mode. The code does not guarantee that every existing path is collision-free.
