package first.robot.mechanisms.swerve;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;

import static org.wpilib.units.Units.*;
import static first.robot.constants.RobotConstants.DriveTrainConstants.*;

public final class RobotConfigConstants {

    public static final RobotConfig ROBOT_CONFIG = createRobotConfig();
    public static final PathConstraints PATH_CONSTRAINTS = createPathConstraints();

    private static RobotConfig createRobotConfig() {
        // Module configuration mapped from JSON
        ModuleConfig moduleConfig = new ModuleConfig(
                WheelRadius.in(Meters), // driveWheelRadius (m)
                MaxDriveSpeedAtNominalVoltage.in(MetersPerSecond),  // maxDriveSpeed (m/s)
                WheelCOF,
                DCMotor.getKrakenX60(1).withReduction(DriveGearRatio), // driveMotorType ("krakenX60") + driveGearing
                DriveCurrentLimit.in(Amps),  // driveCurrentLimit (Amps)
                1      // numMotors per module
        );

        // Holonomic swerve configuration mapped from JSON
        var robotConfig = new RobotConfig(
                RobotTotalMass.in(Kilograms),               // robotMass (kg)
                RobotTotalMOI.in(KilogramSquareMeters),     // robotMOI (kg*m^2)
                moduleConfig,
                SwerveFrontLeft.DriveOffset,                         // FL (flModuleX, flModuleY)
                SwerveFrontRight.DriveOffset,                        // FR (frModuleX, frModuleY)
                SwerveBackLeft.DriveOffset,                          // BL (blModuleX, blModuleY)
                SwerveBackRight.DriveOffset                          // BR (brModuleX, brModuleY)
        );

        return robotConfig;
    }

    private static PathConstraints createPathConstraints() {
        var pathConstraints = new PathConstraints(
                PathPlannerMaxVelocity.in(MetersPerSecond),
                PathPlannerMaxAcceleration.in(MetersPerSecondPerSecond),
                PathPlannerMaxAngularVelocity.in(RadiansPerSecond),
                PathPlannerMaxAngularAcceleration.in(RadiansPerSecondPerSecond)
        );
        return pathConstraints;
    }

    private RobotConfigConstants() {}
}
