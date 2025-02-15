package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.vision.VisionConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.littletonrobotics.junction.Logger;

public class PathfindingCommands {
  private static final List<Pose2d> BLUE_ALGAE_POSES = buildReafPositions(0.0);
  private static final List<Pose2d> BLUE_CORAL_POSES_RIGHT = buildReafPositions(0.33 / 2.0);
  private static final List<Pose2d> BLUE_CORAL_POSES_LEFT = buildReafPositions(-0.33 / 2.0);
  private static final List<Pose2d> BLUE_HUMAN_PLAYER_POSES = new ArrayList<>();
  private static final List<Pose2d> BLUE_PROCESSOR_POSES = new ArrayList<>();

  // TODO: Determine appropriate pathing constraints
  private static final PathConstraints CONSTRAINTS = new PathConstraints(3.0, 5.0, 6.0, 10.0);

  public static Command driveToNearestCoralRight(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES_RIGHT);
  }

  public static Command driveToNearestCoralLeft(Drive drive) {
    return driveToNearest(drive, BLUE_CORAL_POSES_LEFT);
  }

  public static Command driveToNearestAlgae(Drive drive) {
    return driveToNearest(drive, BLUE_ALGAE_POSES);
  }

  public static Command driveToNearestHumanPlayer(Drive drive) {
    return driveToNearest(drive, BLUE_HUMAN_PLAYER_POSES);
  }

  public static Command driveToNearestProcessor(Drive drive) {
    return driveToNearest(drive, BLUE_PROCESSOR_POSES);
  }

  private static Command driveToNearest(Drive drive, List<Pose2d> canidatePoses) {
    return Commands.defer(
        () -> {
          Pose2d currentPose = drive.getPose();

          // Flip the current pose onto the blue alliance
          if (AutoBuilder.shouldFlip()) {
            currentPose = FlippingUtil.flipFieldPose(currentPose);
          }

          Logger.recordOutput("Pathfinder/Canidates", canidatePoses.toArray(new Pose2d[0]));
          Pose2d targetBlue = currentPose.nearest(canidatePoses);

          // Use the flipped version that mirrors the target to the correct alliance
          // TODO: Using pathfindThenFollowPath may be more accurate
          return AutoBuilder.pathfindToPoseFlipped(targetBlue, CONSTRAINTS);
        },
        Set.of(drive));
  }

  // This impl is a disaster but it works
  private static List<Pose2d> buildReafPositions(double offset) {
    Pose2d aprilTag = VisionConstants.aprilTagLayout.getTagPose(18).get().toPose2d();
    Pose2d aprilTag2 = VisionConstants.aprilTagLayout.getTagPose(21).get().toPose2d();

    Pose2d initialPoint =
        aprilTag.plus(new Transform2d(DriveConstants.wheelBase / 2.0, offset, Rotation2d.kZero));
    Pose2d center =
        new Pose2d(
            aprilTag.getTranslation().plus(aprilTag2.getTranslation()).div(2.0), Rotation2d.kZero);

    Transform2d delta = initialPoint.minus(center);

    List<Pose2d> list = new ArrayList<>();
    int positions = 6;
    for (int i = 0; i < positions; i++) {
      Rotation2d rot = new Rotation2d(Degrees.of(360.0 / positions * i));
      Pose2d point = center.plus(new Transform2d(Translation2d.kZero, rot).plus(delta));

      list.add(point);
    }

    return list;
  }
}
