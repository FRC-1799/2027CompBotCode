// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.mechanisms.swerve.CommandSwerveDrivetrain;
import first.robot.mechanisms.swerve.TunerConstants;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.OpModeRobot;
import first.robot.constants.DriverConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.DataLogManager;

public class Robot extends OpModeRobot {
  private static Robot _instance;

  private final TelemetryLogger _telemetry = new TelemetryLogger();
  public final RobotLogging _logger = RobotLogging.getInstance();

  public final CommandSwerveDrivetrain swerveDriveTrain = TunerConstants.createDrivetrain();
  public final CommandGamepad gameController =
      new CommandGamepad(DriverConstants.DRIVER_CONTROLLER_PORT);

  private final Field2d m_field = new Field2d();

  private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
          .getStructTopic("Field/RobotPose", Pose2d.struct)
          .publish();

  public Robot() {
    _instance = this;
    DataLogManager.start();

    swerveDriveTrain.registerTelemetry(swerveDriveState -> _telemetry.telemeterize(swerveDriveState));
  }

  @Override
  public void robotPeriodic() {
    super.robotPeriodic();
    Scheduler.getDefault().run();

    //posePublisher.set(swerveDriveTrain.getState().Pose);
  }

  public static Robot getInstance() {
    return _instance;
  }
}
