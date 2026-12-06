package first.robot;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.telemetry.Telemetry;

public class TelemetryLogger { // Renamed to avoid colliding with org.wpilib.telemetry.Telemetry
    private final double maxSpeed;

    public TelemetryLogger(double maxSpeed) {
        this.maxSpeed = maxSpeed;
        SignalLogger.start();
    }

    /**
     * Method matching Consumer<SwerveDriveState> for drivetrain.registerTelemetry(...)
     */
    public void telemeterize(SwerveDriveState state) {
        Telemetry.log("DriveState/Pose", state.Pose);
        Telemetry.log("DriveState/Velocities", state.Velocity); // Use state.Speeds if on an earlier alpha
        Telemetry.log("DriveState/ModuleVelocities", state.ModuleVelocities);
        Telemetry.log("DriveState/ModuleTargets", state.ModuleTargets);
        Telemetry.log("DriveState/ModulePositions", state.ModulePositions);
        Telemetry.log("DriveState/OdometryPeriod", state.OdometryPeriod);

        SignalLogger.writeStruct("DriveState/Pose", Pose2d.struct, state.Pose);
        SignalLogger.writeDouble("DriveState/OdometryPeriod", state.OdometryPeriod, "seconds");
    }
}
