package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;

public class PathfindingCommands {
  private static final Pose2d[] BLUE_CORAL_POSES = new Pose2d[] {};
  private static final Pose2d[] BLUE_HUMAN_PLAYER_POSES = new Pose2d[] {};
  private static final Pose2d[] BLUE_PROCESSOR_POSES = new Pose2d[] {};

  // TODO: Determine appropriate pathing constraints
  private static final PathConstraints CONSTRAINTS = new PathConstraints(0.0, 0.0, 0.0, 0.0);

  public static Command driveToNearestCoral(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES);
  }

  public static Command driveToNearestHumanPlayer(Drive drive) {
    return driveToNearest(drive, BLUE_HUMAN_PLAYER_POSES);
  }

  public static Command driveToNearestProcessor(Drive drive) {
    return driveToNearest(drive, BLUE_PROCESSOR_POSES);
  }

  private static Command driveToNearest(Drive drive, Pose2d[] canidatePoses) {
    return Commands.defer(
        () -> {
          Pose2d targetBlue = getNearest(drive.getPose(), canidatePoses);

          // Use the flipped version that mirrors the target to the correct alliance
          return AutoBuilder.pathfindToPoseFlipped(targetBlue, CONSTRAINTS);
        },
        Set.of(drive));
  }

  /**
   * Identifies which of the canidate poses is closest to the current pose
   *
   * @param currentPose The robot's current pose
   * @param canidatePoses The canidate poses when on blue alliance
   * @return The closest pose (blue alliance)
   */
  private static Pose2d getNearest(Pose2d currentPose, Pose2d[] canidatePoses) {
    // Flip the current pose on to the blue alliance
    if (AutoBuilder.shouldFlip()) {
      currentPose = FlippingUtil.flipFieldPose(currentPose);
    }

    // Loop over each canidate and find the closest one
    Pose2d bestPose = canidatePoses[0];
    for (int i = 1; i < canidatePoses.length; i++) {
      Pose2d canidatePose = canidatePoses[i];

      double canidateDist = canidatePose.minus(currentPose).getTranslation().getNorm();
      double bestDist = bestPose.minus(currentPose).getTranslation().getNorm();

      if (canidateDist < bestDist) {
        bestPose = canidatePose;
      }
    }
    return bestPose;
  }
}
