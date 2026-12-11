package first.robot.mechanisms.swerve;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import first.robot.mechanisms.swerve.RobotConfigConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.Timer;
import org.wpilib.util.Pair;

import java.util.Collections;
import java.util.List;

/*
 * PathPlanner doesn't use CommandV3
 * PathPlanner hasn't published a 2027 version yet
 * This gives the team full control of pathfinding based on A* with obstacle avoidance
 */
public class ManualPathfinder {
    private final PPHolonomicDriveController controller;
    private final RobotConfig robotConfig = RobotConfigConstants.ROBOT_CONFIG;
    private final PathConstraints constraints = RobotConfigConstants.PATH_CONSTRAINTS;
    private final Timer trajectoryTimer = new Timer();
    private final Timer obstacleUpdateTimer = new Timer();

    private PathPlannerTrajectory activeTrajectory = null;
    private GoalEndState goalEndState;
    private List<Pair<Translation2d, Translation2d>> lastObstacles = Collections.emptyList();
    // Throttle obstacle replanning to 10 Hz (0.1s) so AD* has time to finish solving
    private static final double REPLAN_INTERVAL_SECONDS = 0.10;

    public ManualPathfinder() throws Exception {
        this.controller = new PPHolonomicDriveController(
                new PIDConstants(5.0, 0.0, 0.0),
                new PIDConstants(5.0, 0.0, 0.0)
        );

        Pathfinding.ensureInitialized();
        obstacleUpdateTimer.start();
    }

    public void startPathfind(
            Pose2d currentPose,
            Pose2d targetPose,
            double endVelocityMetersPerSec,
            List<Pair<Translation2d, Translation2d>> initialObstacles
    ) {
        this.activeTrajectory = null;
        this.goalEndState = new GoalEndState(endVelocityMetersPerSec, targetPose.getRotation());
        this.lastObstacles = initialObstacles != null ? initialObstacles : Collections.emptyList();

        Pathfinding.setDynamicObstacles(this.lastObstacles, currentPose.getTranslation());
        Pathfinding.setStartPosition(currentPose.getTranslation());
        Pathfinding.setGoalPosition(targetPose.getTranslation());
        obstacleUpdateTimer.restart();
    }

    /**
     * Call every 20ms loop with the latest robot pose, velocities, and live obstacle list.
     */
    public ChassisVelocities update(
            Pose2d currentPose,
            ChassisVelocities currentRobotRelativeSpeeds,
            List<Pair<Translation2d, Translation2d>> liveObstacles
    ) {
        List<Pair<Translation2d, Translation2d>> currentObstacles =
                liveObstacles != null ? liveObstacles : Collections.emptyList();

        // 1. Trigger a background replan if obstacles changed and enough time has passed
        if (obstacleUpdateTimer.hasElapsed(REPLAN_INTERVAL_SECONDS)
                && !currentObstacles.equals(lastObstacles)) {

            lastObstacles = List.copyOf(currentObstacles);
            // Passing currentPose.getTranslation() tells AD* to replan from where the robot is RIGHT NOW
            Pathfinding.setDynamicObstacles(lastObstacles, currentPose.getTranslation());
            obstacleUpdateTimer.restart();
        }

        // 2. Swap in the newly calculated path as soon as the background thread finishes
        if (Pathfinding.isNewPathAvailable()) {
            PathPlannerPath path = Pathfinding.getCurrentPath(constraints, goalEndState);

            if (path != null) {
                // Passing currentRobotRelativeSpeeds ensures smooth velocity continuity mid-motion
                activeTrajectory = path.generateTrajectory(
                        currentRobotRelativeSpeeds,
                        currentPose.getRotation(),
                        robotConfig
                );
                trajectoryTimer.restart();
            }
        }

        if (activeTrajectory == null) {
            return new ChassisVelocities();
        }

        // 3. Follow the active trajectory
        double elapsed = trajectoryTimer.get();
        if (elapsed >= activeTrajectory.getTotalTimeSeconds()) {
            return controller.calculateRobotRelativeSpeeds(currentPose, activeTrajectory.getEndState());
        }

        PathPlannerTrajectoryState targetState = activeTrajectory.sample(elapsed);
        return controller.calculateRobotRelativeSpeeds(currentPose, targetState);
    }

    public static Pair<Translation2d, Translation2d> createObstacleBox(
            Translation2d obstacleCenter,
            double obstacleRadiusMeters,
            double robotPaddingMeters
    ) {
        double halfSize = obstacleRadiusMeters + robotPaddingMeters;
        return new Pair<>(
                new Translation2d(obstacleCenter.getX() - halfSize, obstacleCenter.getY() - halfSize),
                new Translation2d(obstacleCenter.getX() + halfSize, obstacleCenter.getY() + halfSize)
        );
    }
}
