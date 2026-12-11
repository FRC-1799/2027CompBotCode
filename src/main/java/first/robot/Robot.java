// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.constants.FieldConstants2026;
import first.robot.mechanisms.swerve.CommandSwerveDrivetrain;
import first.robot.mechanisms.swerve.TunerConstants;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.OpModeRobot;
import first.robot.constants.RobotConstants;
import org.wpilib.system.DataLogManager;

public class Robot extends OpModeRobot {
  private static Robot _instance;

  private final TelemetryLogger _telemetry = new TelemetryLogger();
  public final RobotLogging _logger = RobotLogging.getInstance();

  public final CommandSwerveDrivetrain swerveDriveTrain = TunerConstants.createDrivetrain();
  public final CommandGamepad gameController =
      new CommandGamepad(RobotConstants.DriverConstants.DRIVER_CONTROLLER_PORT);

  public Robot() {
    _instance = this;
    DataLogManager.start();

    swerveDriveTrain.registerTelemetry(swerveDriveState -> _telemetry.telemeterize(swerveDriveState));
  }

  @Override
  public void robotPeriodic() {
    super.robotPeriodic();
    Scheduler.getDefault().run();
  }

  public static Robot getInstance() {
    return _instance;
  }
}
