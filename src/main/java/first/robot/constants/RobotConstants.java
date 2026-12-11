// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.*;

import static org.wpilib.units.Units.*;

public final class RobotConstants {

  public final class DriverConstants {
    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final LinearVelocity RobotMaxSpeed = MetersPerSecond.of(1.0);
    public static final AngularVelocity RobotMaxAngularRate = RadiansPerSecond.of(1.0);
  }

  /**
   * Single source of truth for all physical drivetrain constants. Both the CTRE Phoenix 6 swerve
   * configuration and the PathPlanner trajectory generator read their geometry, gearing, and wheel
   * values from here, so the two can never drift apart.
   */
  public final class DriveTrainConstants {

      public static final Mass RobotTotalMass = Pounds.of(100.0);
      public static final MomentOfInertia RobotTotalMOI = KilogramSquareMeters.of(6.883);
      public static final Distance WheelRadius = Inches.of(2.0);
      public static final Voltage NominalVoltage = Volts.of(12.0);
      public static final LinearVelocity MaxDriveSpeedAtNominalVoltage = MetersPerSecond.of(1.0);
      public static final double WheelCOF = 1.2;

      public static final double DriveGearRatio = 7.03;
      public static final Current DriveCurrentLimit = Amp.of(60.0);
      public static final double DriveSteerRatio = 26.0;

      // Wheels should be square or rectangular
      public static final Distance SwerveMirrorXMeter = Inches.of(10.0);
      public static final Distance SwerveMirrorYMeter = Inches.of(10.0);
      public static final Distance SwerveTrackWidth = SwerveMirrorXMeter.times(2);

      public static final SwerveModuleConfig SwerveFrontRight = new SwerveModuleConfig(
              new Translation2d(SwerveMirrorXMeter.in(Meters), -SwerveMirrorYMeter.in(Meters)),
              4,
              5,
              6
      );

      public static final SwerveModuleConfig SwerveFrontLeft = new SwerveModuleConfig(
              new Translation2d(SwerveMirrorXMeter.in(Meters), SwerveMirrorYMeter.in(Meters)),
              1,
              2,
              3
      );

      public static final SwerveModuleConfig SwerveBackLeft = new SwerveModuleConfig(
              new Translation2d(-SwerveMirrorXMeter.in(Meters), SwerveMirrorYMeter.in(Meters)),
              7,
              8,
              9
      );

      public static final SwerveModuleConfig SwerveBackRight = new SwerveModuleConfig(
              new Translation2d(-SwerveMirrorXMeter.in(Meters), -SwerveMirrorYMeter.in(Meters)),
              10,
              11,
              12
      );

      public static final Distance RobotWidth = (SwerveMirrorXMeter.times(2).plus(Inches.of(5.0)));
      public static final Distance RobotLength = (SwerveMirrorYMeter.times(2).plus(Inches.of(5.0)));

      // PathPlanner
      public static final LinearVelocity PathPlannerMaxVelocity = MetersPerSecond.of(3.0);
      public static final LinearAcceleration PathPlannerMaxAcceleration = MetersPerSecondPerSecond.of(3.00);
      public static final AngularVelocity PathPlannerMaxAngularVelocity = DegreesPerSecond.of(540.0);
      public static final AngularAcceleration PathPlannerMaxAngularAcceleration = DegreesPerSecondPerSecond.of(720.0);
  }

  public static class SwerveModuleConfig {
      public final Translation2d DriveOffset;
      public final int DriveCanId;
      public final int DriveEncoderCanId;
      public final int SteerCanId;

      SwerveModuleConfig(
              Translation2d DriveOffset,
              int DriveCanId,
              int SteerCanId,
              int DriveEncoderCanId
      ) {
          this.DriveOffset = DriveOffset;
          this.DriveCanId = DriveCanId;
          this.DriveEncoderCanId = DriveEncoderCanId;
          this.SteerCanId = SteerCanId;
      }
  }
}