package first.robot.opmode;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.Robot;
import first.robot.constants.FieldConstants2026;
import first.robot.mechanisms.swerve.ManualPathfinder;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

@Autonomous(name = "Pathfind Auto", group = "Auto")
public class ExampleAuto extends PeriodicOpMode {
  private final Robot robot;
  private final ManualPathfinder pathfinder;
  private final SwerveRequest.ApplyRobotVelocity driveRequest =
          new SwerveRequest.ApplyRobotVelocity()
                  .withDriveRequestType(DriveRequestType.Velocity);

  private Command autoCommand;

  private static final Pose2d TARGET_POSE = new Pose2d(
          FieldConstants2026.fieldMiddle.getX(),
          FieldConstants2026.fieldMiddle.getY(),
          Rotation2d.ZERO);

  public ExampleAuto(Robot robot) throws Exception {
    this.robot = robot;
    this.pathfinder = new ManualPathfinder();
  }

  private Command pathfindToPose(Pose2d targetPose) {
    return robot.swerveDriveTrain.run(coroutine -> {
      var initialState = robot.swerveDriveTrain.getState();
      pathfinder.startPathfind(
              initialState.Pose,
              targetPose,
              0.0,
              robot.swerveDriveTrain.LiveObstacles
      );

      while (!pathfinder.isFinished()) {
        var state = robot.swerveDriveTrain.getState();

        ChassisVelocities velocity = pathfinder.update(
                state.Pose,
                state.Velocity,
                robot.swerveDriveTrain.LiveObstacles
        );
        robot.swerveDriveTrain.setControl(driveRequest.withVelocity(velocity));

        coroutine.yield();
      }
    }).whenCanceled(() -> {
      // Immediate cleanup because the command has already exited
      var state = robot.swerveDriveTrain.getState();
      pathfinder.reset(state.Pose);
      robot.swerveDriveTrain.setControl(driveRequest.withVelocity(new ChassisVelocities()));
    }).named("ManualPathfind");
  }

  @Override
  public void start() {
    autoCommand = pathfindToPose(TARGET_POSE);
    Scheduler.getDefault().schedule(autoCommand);
  }

  @Override
  public void periodic() {
    var state = robot.swerveDriveTrain.getState();
    ChassisVelocities targetSpeeds = pathfinder.update(
            state.Pose,
            state.Velocity,
            robot.swerveDriveTrain.LiveObstacles
    );

    robot.swerveDriveTrain.setControl(driveRequest.withVelocity(targetSpeeds));
  }

  @Override
  public void end() {
    // Cancel the scheduled command if the OpMode ends early
    if (autoCommand != null) {
      Scheduler.getDefault().cancel(autoCommand);
    }
  }
}