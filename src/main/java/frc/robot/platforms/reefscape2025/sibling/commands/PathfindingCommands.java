package frc.robot.platforms.reefscape2025.sibling.commands;

import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static frc.robot.util.Log.logf;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.platforms.reefscape2025.sibling.commands.hold_pose.HoldLastPathPlannerPoseCommand;
import frc.robot.platforms.reefscape2025.sibling.commands.hold_pose.HoldPoseCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.vision.VisionConstants;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Set;
import org.littletonrobotics.junction.Logger;

public class PathfindingCommands {
  // todo: Determine appropriate pathing constraints
  public static final PathConstraints CONSTRAINTS =
      new PathConstraints(3.0, 4.0, 2 * Math.PI, 4 * Math.PI);
  public static final PathConstraints CONSTRAINTS_SLOW =
      new PathConstraints(1.0, 1.0, 2 * Math.PI, 4 * Math.PI);
  private static final Distance LINEUP_DISTANCE = Centimeters.of(0);
  private static final Distance CHUTE_SPACING = Inches.of(8);

  // changed, was 0.07 to get closer
  public static final List<PathData> BLUE_ALGAE_POSES_L3 =
      buildReefPositions(Meters.of(-0.02), Meters.of(0.0));
  public static final List<PathData> BLUE_ALGAE_POSES_L2 =
      buildReefPositions(Meters.of(.3), Meters.of(0));

  public static final List<PathData> BLUE_CORAL_POSES_RIGHT_L4 =
      buildReefPositions(Inches.of(2.5), Inches.of(4)); // was
  // around
  // 4
  public static final List<PathData> BLUE_CORAL_POSES_LEFT_L4 =
      buildReefPositions(Inches.of(2.5), Inches.of(-4));

  public static final List<PathData> BLUE_CORAL_POSES_RIGHT_L3 =
      buildReefPositions(Inches.of(9.25), Inches.of(3.5));
  public static final List<PathData> BLUE_CORAL_POSES_LEFT_L3 =
      buildReefPositions(Inches.of(9.25), Inches.of(-3.5));

  public static final List<PathData> BLUE_CORAL_POSES_RIGHT_L2 =
      buildReefPositions(Inches.of(9.25), Inches.of(0)); // needs
  // correct
  // offsets
  public static final List<PathData> BLUE_CORAL_POSES_LEFT_L2 =
      buildReefPositions(Inches.of(9.25), Inches.of(0)); // needs
  // correct
  // offsets

  public static final List<PathData> BLUE_CORAL_POSES_L1 =
      buildReefPositions(Inches.of(0), Inches.of(0));

  public static final List<PathData> BLUE_HUMAN_PLAYER_POSES =
      buildCoralChutePositions(Meters.of(-0.08), Meters.of(0.0), 12, 13);
  public static final List<PathData> BLUE_HUMAN_PLAYER_POSES_RIGHT =
      buildCoralChutePositions(Meters.of(-0.08), Meters.of(0.0), 12);
  public static final List<PathData> BLUE_HUMAN_PLAYER_POSES_LEFT =
      buildCoralChutePositions(Meters.of(-0.08), Meters.of(0.0), 13);

  public static final List<PathData> BLUE_PROCESSOR_POSES =
      buildAprilTagRelativePositions(Meters.of(.40), Meters.of(0), 16);
  public static final List<PathData> BLUE_BARGE_POSES =
      buildAprilTagRelativePositions(Meters.of(1.0), Meters.of(0), 14);

  public record PathData(PathPlannerPath path, Pose2d start, Pose2d end) {}
  ;

  public static void addPathsToTelemetry() {
    Logger.recordOutput(
        "AlignmentPaths/NearestAlgae",
        BLUE_ALGAE_POSES_L3.stream()
            .flatMap(
                (path) -> path.path().getWaypoints().stream().map((waypoint) -> waypoint.anchor()))
            .toArray(Translation2d[]::new));

    Logger.recordOutput(
        "AlignmentPaths/NearestAlgae",
        BLUE_ALGAE_POSES_L2.stream()
            .flatMap(
                (path) -> path.path().getWaypoints().stream().map((waypoint) -> waypoint.anchor()))
            .toArray(Translation2d[]::new));

    Logger.recordOutput(
        "AlignmentPaths/NearestCoralRight",
        BLUE_CORAL_POSES_RIGHT_L4.stream()
            .flatMap(
                (path) -> path.path().getWaypoints().stream().map((waypoint) -> waypoint.anchor()))
            .toArray(Translation2d[]::new));

    Logger.recordOutput(
        "AlignmentPaths/NearestCoralLeft",
        BLUE_CORAL_POSES_LEFT_L4.stream()
            .flatMap(
                (path) -> path.path().getWaypoints().stream().map((waypoint) -> waypoint.anchor()))
            .toArray(Translation2d[]::new));

    Logger.recordOutput(
        "AlignmentPaths/NearestHumanPlayer",
        BLUE_HUMAN_PLAYER_POSES.stream()
            .flatMap(
                (path) -> path.path().getWaypoints().stream().map((waypoint) -> waypoint.anchor()))
            .toArray(Translation2d[]::new));

    Logger.recordOutput(
        "AlignmentPaths/NearestProcessor",
        BLUE_PROCESSOR_POSES.stream()
            .flatMap(
                (path) -> path.path().getWaypoints().stream().map((waypoint) -> waypoint.anchor()))
            .toArray(Translation2d[]::new));

    Logger.recordOutput(
        "AlignmentPaths/NearestBarge",
        BLUE_BARGE_POSES.stream()
            .flatMap(
                (path) -> path.path().getWaypoints().stream().map((waypoint) -> waypoint.anchor()))
            .toArray(Translation2d[]::new));
  }

  public static Command driveToNearestCoralRightL4(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES_RIGHT_L4).withName("driveToNearestCoralRight");
  }

  public static Command driveToNearestCoralLeftL4(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES_LEFT_L4).withName("driveToNearestCoralLeft");
  }

  public static Command driveToNearestCoralRightL3(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES_RIGHT_L3).withName("driveToNearestCoralRight");
  }

  public static Command driveToNearestCoralLeftL3(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES_LEFT_L3).withName("driveToNearestCoralLeft");
  }

  public static Command driveToNearestCoralRightL2(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES_RIGHT_L2).withName("driveToNearestCoralRight");
  }

  public static Command driveToNearestCoralLeftL2(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES_LEFT_L2).withName("driveToNearestCoralLeft");
  }

  public static Command driveToNearestL1(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES_L1).withName("driveToNearestCoralLeft");
  }

  public static Command driveToNearestAlgaeL3(Drive drive) {
    return driveToNearest(drive, BLUE_ALGAE_POSES_L3).withName("driveToNearestAlgae");
  }

  public static Command driveToNearestAlgaeL2(Drive drive) {
    return driveToNearest(drive, BLUE_ALGAE_POSES_L2).withName("driveToNearestAlgae");
  }

  public static Command driveToNearestHumanPlayer(Drive drive) {
    return driveToNearest(drive, BLUE_HUMAN_PLAYER_POSES).withName("driveToNearestHumanPlayer");
  }

  public static Command driveToNearestProcessor(Drive drive) {
    return driveToNearest(drive, BLUE_PROCESSOR_POSES).withName("driveToNearestProcessor");
  }

  public static Command driveToNearestBarge(Drive drive) {
    return driveToNearest(drive, BLUE_BARGE_POSES).withName("driveToNearestBarge");
  }

  public static Command driveToNearest(Drive drive, List<PathData> canidatePaths) {
    logf("Drive Condition: %d", canidatePaths);
    return Commands.defer(
            () -> {
              Pose2d currentPose = drive.getPose();
              // Flip the current pose onto the blue alliance
              if (AutoBuilder.shouldFlip()) {
                currentPose = FlippingUtil.flipFieldPose(currentPose);
              }

              PathData targetBlue = nearest(currentPose, canidatePaths);

              return commandForPath(drive, targetBlue);
            },
            Set.of(drive))
        .andThen(new HoldLastPathPlannerPoseCommand(drive))
        .withName("driveToNearest");
  }

  public static Command commandForPath(Drive drive, PathData path) {
    return Commands.defer(
            () -> {
              Pose2d currentPose = drive.getPose();

              // Works around a bug in path planner that causes a crash if the robot is
              // within 5cm of the path's starting point
              if (currentPose.getTranslation().getDistance(path.start().getTranslation()) > 0.05) {
                return AutoBuilder.pathfindThenFollowPath(path.path(), CONSTRAINTS);
              } else {
                return AutoBuilder.followPath(path.path());
              }
            },
            Set.of(drive))
        .withName("commandForPath");
  }

  public static Command lineupToNearest(Drive drive, List<PathData> canidatePaths) {
    return Commands.defer(
            () -> {
              Pose2d currentPose = drive.getPose();

              // Flip the current pose onto the blue alliance
              if (AutoBuilder.shouldFlip()) {
                currentPose = FlippingUtil.flipFieldPose(currentPose);
              }

              PathPlannerPath targetBlue = nearest(currentPose, canidatePaths).path();
              return AutoBuilder.followPath(targetBlue);
            },
            Set.of(drive))
        // .andThen(new HoldLastPathPlannerPoseCommand(drive))
        .withName("lineupToNearest");
  }

  public static Command driveToStartOf(Drive drive, List<PathData> canidatePaths) {
    return Commands.defer(
            () -> {
              Pose2d currentPose = drive.getPose();

              // Flip the current pose onto the blue alliance
              if (AutoBuilder.shouldFlip()) {
                currentPose = FlippingUtil.flipFieldPose(currentPose);
              }

              PathData targetBlue = nearest(currentPose, canidatePaths);
              Pose2d targetPose = targetBlue.start();

              // Works around a bug in path planner that causes a crash if the robot is
              // within 5cm of the path's starting point
              if (currentPose.getTranslation().getDistance(targetPose.getTranslation()) > 0.5) {
                return AutoBuilder.pathfindToPoseFlipped(targetPose, CONSTRAINTS);
              } else {
                if (AutoBuilder.shouldFlip()) {
                  targetPose = FlippingUtil.flipFieldPose(targetPose);
                }
                drive.addTrajTarget(targetPose);
                return new HoldPoseCommand(drive).withPose(targetPose).withTimeout(1.5);
              }
            },
            Set.of(drive))
        // .andThen(new HoldLastPathPlannerPoseCommand(drive))
        .withName("driveToStartOf");
  }

  public static Command driveToEndOf(Drive drive, List<PathData> canidatePaths) {
    return Commands.defer(
            () -> {
              Pose2d currentPose = drive.getPose();

              // Flip the current pose onto the blue alliance
              if (AutoBuilder.shouldFlip()) {
                currentPose = FlippingUtil.flipFieldPose(currentPose);
              }

              PathData targetBlue = nearest(currentPose, canidatePaths);
              Pose2d targetPose = targetBlue.end();

              // Works around a bug in path planner that causes a crash if the robot is
              // within 5cm of the path's starting point
              if (currentPose.getTranslation().getDistance(targetPose.getTranslation()) > 0.5) {
                return AutoBuilder.pathfindToPoseFlipped(targetPose, CONSTRAINTS);
              } else {
                if (AutoBuilder.shouldFlip()) {
                  targetPose = FlippingUtil.flipFieldPose(targetPose);
                }
                drive.addTrajTarget(targetPose);
                return new HoldPoseCommand(drive).withPose(targetPose).withTimeout(1.5);
              }
            },
            Set.of(drive))
        // .andThen(new HoldLastPathPlannerPoseCommand(drive))
        .withName("driveToStartOf");
  }

  /** Builds a list of paths to points around the reef */
  private static List<PathData> buildReefPositions(Distance xoffset, Distance yoffset) {
    // Get two opposite reef april tags
    Pose2d aprilTag = VisionConstants.aprilTagLayout.getTagPose(18).get().toPose2d();
    Pose2d aprilTag2 = VisionConstants.aprilTagLayout.getTagPose(21).get().toPose2d();

    // Offset one by the robot's radius and the provided horisontal offset
    // This is used as the point rotated about the center
    Pose2d initialPoint =
        aprilTag.transformBy(
            new Transform2d(
                xoffset.in(Meters) + DriveConstants.bumperSize.in(Meters) / 2.0,
                yoffset.in(Meters),
                Rotation2d.kZero));

    // The center is the average of the both april tag's positions
    Translation2d center = aprilTag.getTranslation().plus(aprilTag2.getTranslation()).div(2.0);

    int positions = 6;
    List<PathData> list = new ArrayList<>();
    for (int i = 0; i < positions; i++) {
      // For each reef position, rotate the initial point about the center
      // `i/positions` of a rotation
      Rotation2d rot = new Rotation2d(Degrees.of(360.0 / positions * i));
      Pose2d point = initialPoint.rotateAround(center, rot);

      list.add(lineUpPath(point, 0.0));
    }

    return list;
  }

  /** Builds a list of paths to points in front of each human player chute */
  private static List<PathData> buildCoralChutePositions(
      Distance xoffset, Distance yoffset, int... aprilTags) {
    List<PathData> list = new ArrayList<>();

    for (int i = 0; i < aprilTags.length; i++) {
      Pose2d aprilTag = VisionConstants.aprilTagLayout.getTagPose(aprilTags[i]).get().toPose2d();
      Pose2d centerChute =
          aprilTag.transformBy(
              new Transform2d(
                  xoffset.in(Meters) + DriveConstants.bumperSize.in(Meters) / 2.0,
                  yoffset.in(Meters),
                  Rotation2d.kZero));

      int halfChutePositions = !Constants.isDevelopmentBuild ? 3 : 0;
      for (int chute = -halfChutePositions; chute <= halfChutePositions; chute++) {
        Pose2d chutePoint =
            centerChute.transformBy(
                new Transform2d(0.0, CHUTE_SPACING.in(Meters) * chute, Rotation2d.kZero));

        list.add(lineUpPath(chutePoint, 0.1));
      }
    }

    return list;
  }

  /** Builds a list of paths to points in front of the processor */
  private static List<PathData> buildAprilTagRelativePositions(
      Distance xoffset, Distance yoffset, int... aprilTags) {
    List<PathData> list = new ArrayList<>();

    for (int i = 0; i < aprilTags.length; i++) {
      Pose2d aprilTag = VisionConstants.aprilTagLayout.getTagPose(aprilTags[i]).get().toPose2d();
      Pose2d processor =
          aprilTag.transformBy(
              new Transform2d(
                  xoffset.in(Meters) + DriveConstants.bumperSize.in(Meters) / 2.0,
                  yoffset.in(Meters),
                  Rotation2d.kZero));

      list.add(lineUpPath(processor, 0.0));
    }

    return list;
  }

  /**
   * Takes a provided point and generates a path leading up to it
   *
   * <p>Input orientation is assumed to be that of the corosponding april tag. This method rotates
   * then orientation by 180 deg such that the front of the robot is facing the april tag
   *
   * @param endSpeed
   */
  private static PathData lineUpPath(Pose2d endPoint, double endSpeed) {
    endPoint =
        new Pose2d(endPoint.getTranslation(), endPoint.getRotation().rotateBy(Rotation2d.k180deg));

    Pose2d startPoint = endPoint; // .transformBy(new Transform2d(-LINEUP_DISTANCE.in(Meters), 0.0,
    // Rotation2d.kZero));

    PathPlannerPath path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(startPoint, endPoint),
            List.of(),
            List.of(),
            List.of(),
            List.of(),
            CONSTRAINTS_SLOW,
            new IdealStartingState(CONSTRAINTS_SLOW.maxVelocity(), endPoint.getRotation()),
            new GoalEndState(endSpeed, endPoint.getRotation()),
            false);

    return new PathData(path, startPoint, endPoint);
  }

  /**
   * Returns the nearest PathPlannerPath from a list of PathPlannerPaths. If two or more paths in
   * the list have the same distance from this pose, return the one with the closest rotation
   * component.
   *
   * @param paths The list of paths to find the nearest.
   * @return The nearest PathPlannerPath from the list.
   */
  // Adapted from the implementation is `Pose2d`
  private static PathData nearest(Pose2d reference, List<PathData> paths) {
    return Collections.min(
        paths,
        Comparator.comparing(
                (PathData other) ->
                    reference.getTranslation().getDistance(other.start().getTranslation()))
            .thenComparing(
                (PathData other) ->
                    Math.abs(
                        reference.getRotation().minus(other.start().getRotation()).getRadians())));
  }
}
