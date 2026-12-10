package frc.robot.util;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import frc.lib.PS5Controller;
import frc.robot.subsystems.drive.SwerveConstants;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.subsystems.simulation.MapSimSwerveTelemetry;

/** Driver controls for the drivebase-only robot. One PS5 controller on port 0. */
public class ControlBoard {
  private static final int DRIVER_PORT = 0;

  private static ControlBoard instance;

  private PS5Controller driver = null;
  private final SwerveSubsystem drive = SwerveSubsystem.getInstance();
  private boolean preciseControl = false;

  private final SwerveRequest.FieldCentric driveRequest =
      new SwerveRequest.FieldCentric()
          .withDeadband(SwerveConstants.maxSpeed * 0.05)
          .withRotationalDeadband(SwerveConstants.maxAngularSpeed * 0.1)
          .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
          .withSteerRequestType(SwerveModule.SteerRequestType.Position)
          .withDesaturateWheelSpeeds(true)
          .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.OperatorPerspective);

  private ControlBoard() {
    DriverStation.silenceJoystickConnectionWarning(true);
    tryInit();
  }

  public static ControlBoard getInstance() {
    if (instance == null) instance = new ControlBoard();
    return instance;
  }

  public void tryInit() {
    if (driver == null) {
      driver = new PS5Controller(DRIVER_PORT);
      configureDriverBindings(driver);

      drive.setDefaultCommand(drive.applyRequest(this::getDriverRequest));
      if (Utils.isSimulation())
        drive.registerTelemetry(new MapSimSwerveTelemetry(SwerveConstants.maxSpeed)::telemeterize);
      System.out.println("Driver Initialized");
    }
  }

  public void displayUI() {}

  private void configureDriverBindings(PS5Controller controller) {
    // Reset heading to the alliance perspective. Works while disabled too, so the robot can be
    // re-zeroed before enabling.
    controller.circleButton.onTrue(
        new InstantCommand(() -> drive.setRobotRotationByAlliance()).ignoringDisable(true));

    // Precise mode while held: 20% translation, 30% rotation.
    controller.rightBumper.whileTrue(
        new StartEndCommand(() -> preciseControl = true, () -> preciseControl = false)
            .withName("Precise Control Toggle"));
  }

  public SwerveRequest getDriverRequest() {
    if (driver == null) return null;

    double scale = preciseControl ? 0.2 : 1.0;
    double rotScale = preciseControl ? 0.30 : 1.0;

    // Rotation is squared (sign kept) for finer control near center.
    double rawStickRot = driver.rightHorizontalJoystick.getAsDouble();
    double rot =
        rotScale
            * SwerveConstants.maxAngularSpeed
            * Math.copySign(rawStickRot * rawStickRot, rawStickRot);

    double x = driver.leftVerticalJoystick.getAsDouble();
    double y = driver.leftHorizontalJoystick.getAsDouble();

    return driveRequest
        .withVelocityX(SwerveConstants.maxSpeed * x * scale)
        .withVelocityY(SwerveConstants.maxSpeed * y * scale)
        .withRotationalRate(rot);
  }
}
