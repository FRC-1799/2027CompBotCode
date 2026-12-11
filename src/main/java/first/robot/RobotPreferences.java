package first.robot;

import first.robot.constants.FieldConstants2026;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.preferences.Preferences;

import static org.wpilib.units.Units.Degrees;

public class RobotPreferences {

    public static final String simInitialRobotPose = "Simulation/Initial Position";

    private RobotPreferences() {

        registerPose3dPreference(simInitialRobotPose, new Pose3d(
                new Translation3d(FieldConstants2026.outpost.getX(), FieldConstants2026.outpost.getY(), 0.0),
                new Rotation3d(0.0, 0.0, 0.0)
        ));

    }

    private static final class Holder {
        static final RobotPreferences INSTANCE = new RobotPreferences();
    }

    /**
     * Call this to get an instance of the preferences
     *
     */
    public static RobotPreferences getInstance() {
        return Holder.INSTANCE;
    }


    public Pose3d simInitialRobotPose() {
        return getPose3dPreference(simInitialRobotPose);
    }


    public static void registerPose3dPreference(String key, Pose3d val) {
        registerDoublePreference(key + "/Roll", val.getRotation().getMeasureX().in(Degrees));
        registerDoublePreference(key + "/Pitch", val.getRotation().getMeasureY().in(Degrees));
        registerDoublePreference(key + "/Yaw", val.getRotation().getMeasureZ().in(Degrees));
        registerDoublePreference(key + "/X", val.getX());
        registerDoublePreference(key + "/Y", val.getY());
        registerDoublePreference(key + "/Z", val.getZ());
    }
    public Pose3d getPose3dPreference(String key) {
        return new Pose3d(
                new Translation3d(
                        Preferences.getDouble(key + "/X", 0),
                        Preferences.getDouble(key + "/Y", 0),
                        Preferences.getDouble(key + "/Z", 0)
                ),
                new Rotation3d(
                        Degrees.of(Preferences.getDouble(key + "/Roll", 0)),
                        Degrees.of(Preferences.getDouble(key + "/Pitch", 0)),
                        Degrees.of(Preferences.getDouble(key + "/Yaw", 0))
                )
        );
    }

    private static void registerDoublePreference(String key, double val) {
        if (!Preferences.containsKey(key)) Preferences.initDouble(key, val);

    }
}

