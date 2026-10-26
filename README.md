# Team 1506 FRC 2026 Rebuild

Team 1506's FRC (FIRST Robotics Competition) robot code for the 2026 "Rebuild" season. Built on WPILib's Java command-based framework with physics-based desktop simulation via maple-sim.

## Quick Start

**See [`CLAUDE.md`](CLAUDE.md)** for full project overview, architecture, and working conventions.

### Running the code

```bash
./gradlew build              # Compile and run checks
./gradlew simulateJava       # Run physics-based desktop simulation
./gradlew deploy             # Deploy to the roboRIO
```

### Desktop Simulation

This repo includes **physics-based desktop simulation** with MapleSim swerve, fuel pickup/outtake, shooter sensor feedback, ballistic shots, hub scoring, and approximate Limelight vision. Existing auto-aim, shoot-on-the-move, and PathPlanner commands run against the simulated sensors.

Use **Java 17**, run `./gradlew simulateJava`, and enable the robot in the simulation GUI. In AdvantageScope, import [`docs/advantagescope-simulation.json`](docs/advantagescope-simulation.json) and connect via NetworkTables 4 to `127.0.0.1`. The layout uses the **2026 KitBot** placeholder model, which can be replaced later.

**See [`docs/simulation.md`](docs/simulation.md)** for controller mappings, setup, tuning assumptions, limitations, and troubleshooting.

## Structure

- **`src/main/java/frc/robot/`** — robot code entry point and subsystems
- **`src/main/deploy/pathplanner/`** — autonomous paths and autos (edited via PathPlanner GUI)
- **`vendordeps/`** — third-party libraries (CTRE, WPILib, maple-sim, etc.)
- **`docs/`** — supplemental documentation (simulation, etc.)

For detailed architecture and component overview, see [`CLAUDE.md`](CLAUDE.md).
