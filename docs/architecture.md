# Architecture Overview

This document describes the high-level architecture of the robot code, the control flow, and the design patterns used throughout the codebase.

## System Diagram

```
Main.java
  └─ Robot.java (TimedRobot, 50Hz)
       ├─ CommandScheduler (runs all subsystem periodic + commands)
       │    ├─ SwerveSubsystem (drive control, PathPlanner AutoBuilder)
       │    │    └─ [sim] MapleSimSwerveDrivetrain (200Hz physics)
       │    ├─ PhotonVisionSubsystem (drains the front and side PhotonVision cameras once per loop)
       │    ├─ Odometry (filters + fuses vision into the swerve pose estimator, Field2d)
       │    ├─ [sim] PhotonVisionSim (fake cameras driven by MapleSim ground truth)
       │    └─ [future subsystems...]
       ├─ ControlBoard (driver PS5 controller bindings → SwerveRequests)
       └─ TunableParameter.updateAll() (SmartDashboard polling, currently commented out)
```

## Robot Lifecycle

The robot program follows WPILib's `TimedRobot` lifecycle. The main loop runs at **50Hz** (20ms period).

### Initialization Sequence

```
1. JVM starts → Main.main() → RobotBase.startRobot(Robot::new)
2. Robot() constructor:
   a. DataLogManager.start()         ← records all NT data to a .wpilog
   b. CommandScheduler.getInstance() ← gets the singleton scheduler
   c. SwerveSubsystem.getInstance()  ← creates the drivetrain (and MapleSim in sim)
   d. ControlBoard.getInstance()     ← creates the driver controller (wrapped in try/catch)
3. robotInit():
   a. [real robot only] PortForwarder 5800 → PhotonVision coprocessor (10.7.51.11), PV UI only over USB tether
   b. new RobotContainer()           ← AutoBuilder.buildAutoChooser() → SmartDashboard "Auto Chooser" (no named commands)
   c. Odometry.getInstance()         ← creates PhotonVisionSubsystem first, then Odometry (private constructor)
   d. [sim] PhotonVisionSim.getInstance()
```

**Important**: The initialization order matters.
- `PhotonVisionSubsystem` and `Odometry` are created in `robotInit()`, **before the first scheduler loop**, so vision fuses while disabled and in auto. `resetOdom: false` autos rely on vision having seeded the pose before the match.
- `PhotonVisionSubsystem` must be created **before** `Odometry`. Subsystem `periodic()` methods run in registration order, so PhotonVision drains this loop's camera frames before `Odometry.periodic()` reads them. `Odometry.getInstance()` handles this itself, so `robotInit()` only calls `Odometry.getInstance()`.
- The PortForwarder only carries the PV web UI. Camera preview streams use other ports, so calibrate cameras over the radio or Ethernet.
- The `ControlBoard` depends on `SwerveSubsystem` being initialized.

### Periodic Loop (50Hz)

Every 20ms, WPILib calls:

```
robotPeriodic():
  1. TunableParameter.updateAll()    ← currently commented out
  2. CommandScheduler.run()          ← runs all registered subsystem periodic() + scheduled commands
     ├─ SwerveSubsystem.periodic()  ← publishes pose (+ Sim/PoseErrorMeters in sim)
     ├─ PhotonVisionSubsystem.periodic() ← drains camera frames → VisionObservations
     ├─ Odometry.periodic()         ← filters + fuses vision, accept/reject counts, Field2d update
     ├─ [sim] PhotonVisionSim.periodic() ← renders fake camera frames from ground truth (read next loop)
     └─ [active commands execute]
  3. ControlBoard.displayUI()        ← (currently empty, reserved for dashboard updates)
```

### Mode Transitions

| Event | Method Called | What Happens |
|-------|-------------|--------------|
| DS connects | `driverStationConnected()` | `ControlBoard.tryInit()` — binds the driver controller if not already done |
| Auto starts | `autonomousInit()` | Schedules selected auto from `autoChooser` |
| Auto ends | `autonomousExit()` | Cancels running auto command |
| Teleop starts | `teleopInit()` | Sets alliance perspective (rotates the pose estimate in place if it changed). With no alliance it uses the Blue perspective. |
| Disabled | `disabledInit()` | Stops `SignalLogger` |

## Design Patterns

### 1. Singleton Subsystems

Every subsystem uses the singleton pattern to ensure exactly one instance exists:

```java
public class MySubsystem extends SubsystemBase {
    private static MySubsystem instance;

    public static MySubsystem getInstance() {
        if (instance == null) instance = new MySubsystem();
        return instance;
    }

    private MySubsystem() {
        // Private constructor prevents external instantiation
    }
}
```

**Why**: Subsystems represent physical hardware (one drivetrain, one camera coprocessor). Multiple instances would conflict on hardware resources. The singleton pattern also enables any class to access a subsystem without dependency injection.

### 2. Request-Based State Machines

Subsystems that have multiple operating modes use a request-based state machine pattern:

```java
// State definition
enum SubsystemState { IDLE, ACTIVE, ... }

// Request fields
boolean requestIdle = false;
boolean requestActive = false;

// Request methods (public API)
public void requestIdle() {
    unsetAllRequests();
    requestIdle = true;
}

// State transitions happen in periodic()
@Override
public void periodic() {
    SubsystemState nextState = currentState;
    if (requestIdle) nextState = SubsystemState.IDLE;
    else if (requestActive) nextState = SubsystemState.ACTIVE;

    if (nextState != currentState) {
        currentState = nextState;
        unsetAllRequests();
        // Apply state-specific behavior
    }
}
```

**Why**: This decouples "what we want to do" from "when the transition happens." Commands and the Superstructure call request methods; the subsystem decides when and how to transition. This prevents race conditions and ensures transitions are atomic within a single periodic cycle.

**Used by**: nothing on the drivebase-only branch. The mechanism subsystems that used it were removed; use this pattern when adding mechanisms back.

### 3. Superstructure Coordinator

> Removed on the drivebase-only branch (it was an empty stub). The pattern is described here for when mechanisms come back.

The `Superstructure` is a meta-subsystem that coordinates multiple subsystems through a single state machine. It holds references to all mechanism subsystems and orchestrates their states together.

```java
public class Superstructure extends SubsystemBase {
    private final SwerveSubsystem swerveSubsystem = SwerveSubsystem.getInstance();
    // private final ShooterSubsystem shooterSubsystem = ShooterSubsystem.getInstance();

    enum SuperstructureState { PRE_HOME, IDLE }

    @Override
    public void periodic() {
        // Transitions between states, commanding subsystems as needed
    }
}
```

**Why**: In complex robots, multiple subsystems must move in coordination (e.g., elevator up THEN wrist rotate THEN shoot). The Superstructure enforces safe sequencing and prevents conflicting states.

### 4. Command-Based Framework

This project uses WPILib's [command-based framework](https://docs.wpilib.org/en/stable/docs/software/commandbased/index.html):

- **Subsystems** own hardware and define capabilities
- **Commands** compose subsystem actions into behaviors
- **CommandScheduler** manages command lifecycle (scheduling, interruption, requirements)
- **Triggers** (button presses, conditions) schedule commands

Currently, most logic lives directly in subsystem `periodic()` methods and the `ControlBoard` bindings. As the robot grows in complexity, more logic will move into dedicated `Command` classes.

### 5. CAN Bus Architecture

`Robot.java` defines three CAN buses. On the drivebase-only robot only `Robot.drivebus` has devices. `riobus` and `gamepiecebus` are still defined, because `frc.lib.CTREConfig` defaults to `gamepiecebus`, but nothing is on them.

```
CAN Bus "rio" (Robot.riobus)         CAN Bus "Drivebus" (Robot.drivebus, CANivore)
└─ (unused)                           ├─ FL Drive Motor (10)
                                      ├─ FL Steer Motor (11)
CAN Bus "gamepiecebus"                ├─ FL CANcoder (12)
└─ (unused)                           ├─ FR Drive Motor (20)
                                      ├─ FR Steer Motor (21)
                                      ├─ FR CANcoder (22)
                                      ├─ BR Drive Motor (30)
                                      ├─ BR Steer Motor (31)
                                      ├─ BR CANcoder (32)
                                      ├─ BL Drive Motor (40)
                                      ├─ BL Steer Motor (41)
                                      ├─ BL CANcoder (42)
                                      └─ Pigeon2 IMU (2)
```

**Why**: Swerve drives generate heavy CAN traffic (8 motors + 4 encoders + 1 gyro updating at 250Hz). A dedicated CAN bus prevents this from starving other devices of bandwidth.

Always use the `Robot.riobus` / `Robot.drivebus` / `Robot.gamepiecebus` static fields. `"Drivebus"` (capital D) is the test drivebase's CANivore name. The competition robot's is `"drivebus"`. It must match Phoenix Tuner X exactly.

## File Organization

### Subsystem Package Convention

Each subsystem is organized in its own package:

```
subsystems/
  drive/
    SwerveSubsystem.java     # Main subsystem class
    SwerveConstants.java      # Constants for this subsystem
    Odometry.java             # Related helper subsystem
    generated/
      TunerConstants.java     # Auto-generated, do not edit
  vision/
    PhotonVisionSubsystem.java
    PhotonVisionConstants.java
    PhotonVisionSim.java      # Sim only
```

### Library vs Robot Code

- `frc.lib` — Reusable utilities not specific to this robot (could be used on any FRC robot)
- `frc.robot` — Robot-specific code
- `frc.robot.util` — Robot-specific utilities (ControlBoard, FieldConstants)
- `org.ironmaple.simulation` — Third-party simulation code bundled in-tree

## Data Flow

### Telemetry Pipeline

```
Subsystems → SmartDashboard/NetworkTables → Dashboard (Elastic/Shuffleboard/AdvantageScope)
```

Key telemetry published:
- `Swerve/Pose x`, `Swerve/Pose y`, `Swerve/Rotation` — robot pose from SwerveSubsystem
- `Vision/Front/*`, `Vision/Side/*` — raw PhotonVision poses, tags used, strategy, reprojection error, last reject reason, and accepted/rejected counts (see [Vision & Odometry](vision-and-odometry.md#telemetry-advantagescope))
- `Odometry/VisionRejected`, `Odometry/FrontStable`, `Odometry/PoseStable` — spin gate and vision/odometry agreement
- `Sim/PoseErrorMeters` — fused pose vs MapleSim ground truth (simulation only)
- `Field` — Field2d visualization data
- `DriveState/*` — full swerve module states (simulation telemetry)
- `FieldSimulation/Fuel` — game piece positions (simulation only)
