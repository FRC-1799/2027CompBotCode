package first.robot.mechanisms.swerve;

import org.wpilib.system.Timer;

public class CustomTimer {
    private double startTime = Timer.getMonotonicTimestamp();

    public void restart() {
        startTime = Timer.getMonotonicTimestamp();
    }

    public double get() {
        return Timer.getMonotonicTimestamp() - startTime;
    }
}
