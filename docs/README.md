# Team 751 - 2026 Robot Documentation

Welcome to the documentation for FRC Team 751's 2026 REBUILT season robot code.

> **This branch (`feat/drivebase`) is stripped down to a swerve drivebase plus one PhotonVision camera.** The mechanisms, the second camera, the operator controller and the PathPlanner autos were removed. The swerve config is set up for the **test drivebase** (values from the `cowboy-lift-vscode` branch). See [Swerve Drive](swerve-drive.md) for which chassis that is and what to check before driving.

## Documentation Index

| Document | Description |
|----------|-------------|
| [Getting Started](getting-started.md) | Setup guide for new developers: tools, environment, building, deploying |
| [Architecture Overview](architecture.md) | High-level system design, control flow, and design patterns |
| [Swerve Drive](swerve-drive.md) | Swerve drivetrain: hardware, CTRE Phoenix 6 API, tuning, operator controls |
| [Vision & Odometry](vision-and-odometry.md) | PhotonVision camera, AprilTag localization, sensor fusion, coprocessor bring-up and validation |
| [Autonomous](autonomous.md) | PathPlanner setup, auto routines, path creation, trajectory following |
| [Simulation](simulation.md) | MapleSim physics simulation, AdvantageScope visualization, running in sim |
| [Subsystems Reference](subsystems.md) | Reference for every subsystem (drive, odometry, vision) and a template for adding mechanisms |
| [Utilities](utilities.md) | Library classes: TunableParameter, PS5Controller, CTREConfig, CTREUtil |
| [Field Constants](field-constants.md) | 2026 REBUILT field geometry, AprilTag layout, scoring zones |
| [External Resources](external-resources.md) | Links to all vendor docs, APIs, game manual, and learning resources |

## Quick Reference

```bash
# Build
./gradlew build

# Deploy to robot
./gradlew deploy

# Run simulation
./gradlew simulateJava

# Format code
./gradlew spotlessApply
```

**Team Number:** 751
**Game:** 2026 REBUILT
**Language:** Java 17
**Framework:** WPILib Command-Based + CTRE Phoenix 6 Swerve

## Project Structure

```
src/main/java/
  frc/
    lib/                          # Reusable utility classes
      CTREConfig.java             # CTRE device configuration builder
      CTREUtil.java               # CTRE retry/error handling
      PS5Controller.java          # PS5 DualSense controller wrapper
      TunableParameter.java       # Live SmartDashboard tuning
    robot/
      Constants.java              # Global constants (mostly unused)
      Main.java                   # Entry point (do not modify)
      Robot.java                  # TimedRobot lifecycle, CAN bus definitions
      subsystems/
        drive/
          Odometry.java           # Vision + wheel odometry fusion
          SwerveConstants.java    # Drive speed limits, PathPlanner config
          SwerveSubsystem.java    # Swerve drive subsystem (singleton)
          generated/
            TunerConstants.java   # Tuner X generated swerve config (test drivebase values)
            OldTunerConstants.java # Commented-out backup of an older config
        simulation/
          MapleSimSwerveDrivetrain.java  # CTRE↔MapleSim bridge
          MapSimSwerveTelemetry.java     # Sim telemetry publisher
        vision/
          PhotonVisionConstants.java # Camera names, coprocessor IP, offsets, filters
          PhotonVisionSubsystem.java # Drains the front PV camera → VisionObservations
          PhotonVisionSim.java       # Sim-only fake camera (VisionSystemSim)
      util/
        Constants.java            # CAN IDs (IDConstants)
        ControlBoard.java         # Driver controller bindings, drive request
        FieldConstants.java       # 2026 field geometry from AprilTags
  org/ironmaple/                  # MapleSim physics sim (bundled in-tree)
    simulation/
      SimulatedArena.java         # Central physics world
      IntakeSimulation.java       # Game piece intake sim
      Goal.java                   # Scoring target simulation
      drivesims/                  # Drive train simulation
      gamepieces/                 # Game piece physics
      motorsims/                  # Motor simulation
      seasonspecific/rebuilt2026/  # 2026 field elements
    utils/                        # Math and field mirroring utilities

src/main/deploy/
  pathplanner/                    # PathPlanner auto routines and paths
    autos/                        # Auto routines (.auto). None on this branch yet
    paths/                        # Path definitions (.path)
    settings.json                 # PathPlanner robot configuration
    navgrid.json                  # Navigation grid for pathfinding

vendordeps/                       # Vendor dependency JSON files
```
