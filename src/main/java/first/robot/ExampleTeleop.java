// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.mechanisms.swerve.TunerConstants;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;

import static org.wpilib.units.Units.*;

@Teleop
public class ExampleTeleop implements OpMode {

  private TelemetryLogger logger;

  private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
  private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity


  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
          .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
          .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
  private final SwerveRequest.RobotCentric forwardStraight = new SwerveRequest.RobotCentric()
          .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);

  public ExampleTeleop(Robot robot) {
    var swerveDriveTrain = robot.swerveDriveTrain;
    var joystick = robot.gameController;

    // Note that X is defined as forward according to WPILib convention,
    // and Y is defined as to the left according to WPILib convention.
    swerveDriveTrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            swerveDriveTrain.applyRequest(() ->
                    drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                            .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                            .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
    );

    // Idle while the robot is disabled. This ensures the configured
    // neutral mode is applied to the drive motors while disabled.
    final var idle = new SwerveRequest.Idle();
    RobotModeTriggers.disabled().whileTrue(
            swerveDriveTrain.applyRequest(() -> idle)
    );

    joystick.faceDown().whileTrue(swerveDriveTrain.applyRequest(() -> brake));
    joystick.faceRight().whileTrue(swerveDriveTrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
    ));

    joystick.dpadUp().whileTrue(swerveDriveTrain.applyRequest(() ->
            forwardStraight.withVelocityX(0.5).withVelocityY(0))
    );
    joystick.dpadDown().whileTrue(swerveDriveTrain.applyRequest(() ->
            forwardStraight.withVelocityX(-0.5).withVelocityY(0))
    );

    // Run SysId routines when holding back/start and X/Y.
    // Note that each routine should be run exactly once in a single log.
    joystick.back().and(joystick.faceUp()).whileTrue(swerveDriveTrain.sysIdDynamic(Direction.FORWARD));
    joystick.back().and(joystick.faceLeft()).whileTrue(swerveDriveTrain.sysIdDynamic(Direction.REVERSE));
    joystick.start().and(joystick.faceUp()).whileTrue(swerveDriveTrain.sysIdQuasistatic(Direction.FORWARD));
    joystick.start().and(joystick.faceLeft()).whileTrue(swerveDriveTrain.sysIdQuasistatic(Direction.REVERSE));

    // Reset the field-centric heading on left bumper press.
    joystick.leftBumper().onTrue(
            swerveDriveTrain.run(coroutine -> swerveDriveTrain.seedFieldCentric())
                    .named("Seed Field Centric")
    );

    swerveDriveTrain.registerTelemetry(swerveDriveState -> logger.telemeterize(swerveDriveState));
  }

}
