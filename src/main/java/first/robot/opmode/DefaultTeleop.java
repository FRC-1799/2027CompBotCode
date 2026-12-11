// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.Robot;
import first.robot.TelemetryLogger;
import first.robot.mechanisms.swerve.TunerConstants;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;

import static first.robot.constants.RobotConstants.DriverConstants.*;
import static org.wpilib.units.Units.*;

@Teleop
public class DefaultTeleop implements OpMode {
  private double MaxSpeed = RobotMaxSpeed.in(MetersPerSecond) * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
  private double MaxAngularRate = RobotMaxAngularRate.in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
          .withDeadband(MaxSpeed * 0.1)
          .withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
          .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);

  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
  private final SwerveRequest.RobotCentric forwardStraight = new SwerveRequest.RobotCentric()
          .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);

  public DefaultTeleop(Robot robot) {
    var swerveDriveTrain = robot.swerveDriveTrain;
    var joystick = robot.gameController;

    // Note that X is defined as forward according to WPILib convention,
    // and Y is defined as to the left according to WPILib convention.
    swerveDriveTrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            swerveDriveTrain.applyRequest(() -> {
                      var x = -joystick.getLeftX();
                      var y = -joystick.getLeftY();
                      var r = -joystick.getRightX();

                      return drive.withVelocityX(y * MaxSpeed) // Drive forward with negative Y (forward)
                              .withVelocityY(x * MaxSpeed) // Drive left with negative X (left)
                              .withRotationalRate(r * MaxAngularRate); // Drive counterclockwise with negative X (left)
                    }
            )

    );

    Scheduler.getDefault().schedule(swerveDriveTrain.getDefaultCommand());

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
  }

}
