package first.robot.mechanisms.swerve;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import first.robot.mechanisms.swerve.RobotConfigConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Pair;

import java.util.ArrayList;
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
    private CustomTimer totalTimer = new CustomTimer();
    private final Timer obstacleUpdateTimer = new Timer();

    private Pose2d targetPose = Pose2d.ZERO;
    private boolean _finished = true;
    private boolean _cancelling = false;
    private static final double POSITION_TOLERANCE_METERS = 0.05; // 5 cm
    private static final double ROTATION_TOLERANCE_RADIANS = Math.toRadians(2.0); // 2 deg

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

        Pathfinding.setPathfinder(new LocalADStar());
        Pathfinding.ensureInitialized();
        obstacleUpdateTimer.start();
    }

    public void startPathfind(
            Pose2d currentPose,
            Pose2d targetPose,
            double endVelocityMetersPerSec,
            List<Pair<Translation2d, Translation2d>> initialObstacles
    ) {
        this.targetPose = targetPose;
        this._cancelling = false;
        this._finished = false;
        this.activeTrajectory = null;
        this.goalEndState = new GoalEndState(endVelocityMetersPerSec, targetPose.getRotation());
        this.lastObstacles = initialObstacles != null ? initialObstacles : Collections.emptyList();

        Pathfinding.setStartPosition(currentPose.getTranslation());
        Pathfinding.setGoalPosition(targetPose.getTranslation());
        if (!this.lastObstacles.isEmpty()) {
            Pathfinding.setDynamicObstacles(this.lastObstacles, currentPose.getTranslation());
        }
        obstacleUpdateTimer.restart();
    }

    /**
     * Interrupts pathfinding by generating a smooth braking trajectory
     * to a safe stopping point ahead on the current path.
     */
    public void cancel(
            Pose2d currentPose,
            ChassisVelocities currentRobotRelativeSpeeds) {

        if(_cancelling) {
            clearState(currentPose);
            return;
        }

        // If not currently following a trajectory, clear immediately
        if (activeTrajectory == null || _finished) {
            clearState(currentPose);
            return;
        }

        // 1. Estimate time needed to come to a stop using PathConstraints max acceleration
        double currentSpeed = Math.hypot(
                currentRobotRelativeSpeeds.vx,
                currentRobotRelativeSpeeds.vy
        );
        double maxDecel = constraints.maxAccelerationMPSSq();
        double stopTimeSeconds = currentSpeed / Math.max(maxDecel, 0.5);

        // 2. Sample a safe stopping pose ahead along the existing obstacle-free trajectory
        double stopSampleTime = Math.min(
                trajectoryTimer.get() + stopTimeSeconds,
                totalTimer.get()
        );
        PathPlannerTrajectoryState stopState = activeTrajectory.sample(stopSampleTime);
        Pose2d stopPose = stopState.pose;

        // If already very close to stopPose, finish immediately
        if (currentPose.getTranslation().getDistance(stopPose.getTranslation()) < 0.05) {
            clearState(currentPose);
            return;
        }

        // 3. Build a short 2-point path from currentPose to stopPose ending at 0 m/s
        List<Waypoint> stopWaypoints = PathPlannerPath.waypointsFromPoses(
                currentPose,
                stopPose
        );

        GoalEndState stopEndState = new GoalEndState(0.0, stopPose.getRotation());
        PathPlannerPath brakingPath = new PathPlannerPath(
                stopWaypoints,
                constraints,
                null, // IdealStartingState is null since generateTrajectory uses live chassis speeds
                stopEndState
        );
        brakingPath.preventFlipping = true;

        // 4. Swap in the braking trajectory and disable further dynamic replanning
        this._cancelling = true;
        this.targetPose = stopPose;
        this.goalEndState = stopEndState;
        this._finished = false;
        this.lastObstacles = Collections.emptyList();
        this.activeTrajectory = brakingPath.generateTrajectory(
                currentRobotRelativeSpeeds,
                currentPose.getRotation(),
                robotConfig
        );
        this.trajectoryTimer.restart();

        // Clear dynamic obstacles and consume any pending AD* result
        Pathfinding.setDynamicObstacles(Collections.emptyList(), currentPose.getTranslation());
        if (Pathfinding.isNewPathAvailable()) {
            Pathfinding.getCurrentPath(constraints, goalEndState);
        }
    }

    /**
     * Immediately stops pathfinding and clears state without running a braking trajectory.
     * Use this inside OpMode.end() or Command.withCleanup().
     */
    public void reset(Pose2d currentPose) {
        clearState(currentPose);
        if (Pathfinding.isNewPathAvailable()) {
            Pathfinding.getCurrentPath(constraints, goalEndState);
        }
    }

    private void clearState(Pose2d currentPose) {
        this._cancelling = false;
        this.activeTrajectory = null;
        this._finished = true;
        this.lastObstacles = Collections.emptyList();
        Pathfinding.setDynamicObstacles(Collections.emptyList(), currentPose.getTranslation());
    }

    /**
     * Call every 20ms loop with the latest robot pose, velocities, and live obstacle list.
     */
    public ChassisVelocities update(
            Pose2d currentPose,
            ChassisVelocities currentRobotRelativeSpeeds,
            List<Pair<Translation2d, Translation2d>> liveObstacles
    ) {
        if(!_cancelling) {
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
                    path.preventFlipping = true;
                    // Passing currentRobotRelativeSpeeds ensures smooth velocity continuity mid-motion
                    activeTrajectory = path.generateTrajectory(
                            currentRobotRelativeSpeeds,
                            currentPose.getRotation(),
                            robotConfig
                    );
                    controller.reset(currentPose, currentRobotRelativeSpeeds);
                    trajectoryTimer.restart();
                    _finished = false;

                    publishTrajectory(activeTrajectory);
                }
            }
        }

        if (activeTrajectory == null) {
            _finished = false;
            return new ChassisVelocities();
        }

        // 3. Evaluate completion and follow the active trajectory
        double elapsed = trajectoryTimer.get();
        double totalTime = totalTimer.get();
        boolean timeComplete = elapsed >= totalTime;
        Telemetry.log("PathPlanner/Time/Elapsed", elapsed);
        Telemetry.log("PathPlanner/Time/TotalTime", totalTime);
        Telemetry.log("PathPlanner/Time/TimeComplete", timeComplete);

        double translationError = currentPose.getTranslation().getDistance(targetPose.getTranslation());
        double rotationError = Math.abs(
                currentPose.getRotation().minus(targetPose.getRotation()).getRadians()
        );
        boolean poseWithinTolerance =
                translationError <= POSITION_TOLERANCE_METERS &&
                        rotationError <= ROTATION_TOLERANCE_RADIANS;

        _finished = timeComplete && poseWithinTolerance;

        if (_finished && goalEndState.velocityMPS() == 0.0) {
            if(_cancelling) {
                clearState(currentPose);
            }

            Telemetry.log("PathPlanner/ActivePath", new Pose2d[]{});
            return new ChassisVelocities();
        }

        PathPlannerTrajectoryState targetState = timeComplete
                ? activeTrajectory.getEndState()
                : activeTrajectory.sample(elapsed);

        Telemetry.log("PathPlanner/Time/TargetStatePose", targetState.pose);

        return controller.calculateRobotRelativeSpeeds(currentPose, targetState);
    }

    public boolean isFinished() {
        return _finished;
    }

    public boolean isCancelling() {
        return _cancelling;
    }

    public void publishTrajectory(PathPlannerTrajectory trajectory) {
        Pose2d[] poses = trajectory.getStates().stream()
                .map(state -> state.pose)
                .toArray(Pose2d[]::new);

        Telemetry.log("PathPlanner/ActivePath", poses);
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
