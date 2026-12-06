// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.mechanisms.swerve.CommandSwerveDrivetrain;
import first.robot.mechanisms.swerve.TunerConstants;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.OpModeRobot;
import first.robot.constants.DriverConstants;
import first.robot.mechanisms.ExampleMechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.smartdashboard.Field2d;

public class Robot extends OpModeRobot {
  private TelemetryLogger logger = new TelemetryLogger();

  public final CommandSwerveDrivetrain swerveDriveTrain = TunerConstants.createDrivetrain();
  public final CommandGamepad gameController =
      new CommandGamepad(DriverConstants.DRIVER_CONTROLLER_PORT);

  private final Field2d m_field = new Field2d();

  private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
          .getStructTopic("Field/RobotPose", Pose2d.struct)
          .publish();

  public Robot() {

    swerveDriveTrain.registerTelemetry(swerveDriveState -> logger.telemeterize(swerveDriveState));

  }

  @Override
  public void robotPeriodic() {
    super.robotPeriodic();
    Scheduler.getDefault().run();

    //posePublisher.set(swerveDriveTrain.getState().Pose);
  }
}
