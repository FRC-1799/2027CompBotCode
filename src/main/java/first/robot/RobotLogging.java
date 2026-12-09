package first.robot;

import org.wpilib.util.Alert;

public class RobotLogging {
    private RobotLogging() {}

    private static final class Holder {
        static final RobotLogging INSTANCE = new RobotLogging();
    }

    public static RobotLogging getInstance() {
        return Holder.INSTANCE;
    }

    private final Alert fatalAlert = new Alert("Fault", "FATAL", Alert.Level.HIGH);


    public void LogMessage(String message, Exception e) {
        if(e != null) {
            System.err.println(message + " " + e.getMessage());
            e.printStackTrace();
        } else {
            System.err.println(message);
        }
    }

    public void LogMessage(String message) {
        LogMessage(message, null);
    }

    public void setFatalAlert(Boolean value)
    {
        fatalAlert.set(value);
    }

}
