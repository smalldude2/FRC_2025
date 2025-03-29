package frc.robot.commands;

import static edu.wpi.first.units.Units.Centimeters;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotContainer;
import frc.robot.commands.PathfindingCommands.PathData;
import frc.robot.commands.hold_pose.HoldAdvancePoseCommand;
import frc.robot.commands.hold_pose.HoldLastPathPlannerPoseCommand;
import java.util.List;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class ManualAuto {

  public static void generateManualAutos(
      RobotContainer rc, LoggedDashboardChooser<Command> autoChooser) {

    autoChooser.addOption(
        "Manual S3_C2L4_C0L4",
        coralAuto(
            rc,
            new AutoNode(2, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
            new AutoNode(0, Side.Right, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
            new AutoNode(0, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false)));

    autoChooser.addOption(
        "Manual S1_C4L4_C0L4",
        coralAuto(
            rc,
            new AutoNode(4, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
            new AutoNode(0, Side.Left, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
            new AutoNode(0, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false)));

    autoChooser.addOption(
        "Manual S3_Push_C2L2_C0L4",
        new HoldAdvancePoseCommand(
                rc.drive, new Transform2d(Centimeters.zero(), Centimeters.of(40), Rotation2d.kZero))
            .withTimeout(1.0)
            .andThen(
                coralAuto(
                    rc,
                    new AutoNode(2, Side.Left, 2, HumanPlayer.Right, PrePosition.NearEnd, false),
                    new AutoNode(0, Side.Right, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
                    new AutoNode(0, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false))));

    autoChooser.addOption(
        "Manual S1_Push_C4L2_C0L4",
        new HoldAdvancePoseCommand(
                rc.drive,
                new Transform2d(Centimeters.zero(), Centimeters.of(-40), Rotation2d.kZero))
            .withTimeout(1.0)
            .andThen(
                coralAuto(
                    rc,
                    new AutoNode(4, Side.Right, 2, HumanPlayer.Left, PrePosition.NearEnd, false),
                    new AutoNode(0, Side.Left, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
                    new AutoNode(0, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false))));

    autoChooser.addOption(
        "Manual S3_C2L4_C1L4",
        coralAuto(
            rc,
            new AutoNode(2, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
            new AutoNode(1, Side.Right, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
            new AutoNode(1, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false)));

    autoChooser.addOption(
        "Manual S1_C4L4_C5L4",
        coralAuto(
            rc,
            new AutoNode(4, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
            new AutoNode(5, Side.Left, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
            new AutoNode(5, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false)));

    autoChooser.addOption(
        "Manual S3_Push_C2L2_C1L4",
        new HoldAdvancePoseCommand(
                rc.drive, new Transform2d(Centimeters.zero(), Centimeters.of(40), Rotation2d.kZero))
            .withTimeout(1.0)
            .andThen(
                coralAuto(
                    rc,
                    new AutoNode(2, Side.Left, 2, HumanPlayer.Right, PrePosition.NearEnd, false),
                    new AutoNode(1, Side.Right, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
                    new AutoNode(1, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false))));

    autoChooser.addOption(
        "Manual S1_Push_C4L2_C5L4",
        new HoldAdvancePoseCommand(
                rc.drive,
                new Transform2d(Centimeters.zero(), Centimeters.of(-40), Rotation2d.kZero))
            .withTimeout(1.0)
            .andThen(
                coralAuto(
                    rc,
                    new AutoNode(4, Side.Right, 2, HumanPlayer.Left, PrePosition.NearEnd, false),
                    new AutoNode(5, Side.Left, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
                    new AutoNode(5, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false))));

    autoChooser.addOption(
        "Manual S2_C3L4",
        coralAuto(
            rc, new AutoNode(3, Side.Right, 4, HumanPlayer.DontPickup, PrePosition.NearEnd, true)));
    autoChooser.addOption(
        "Manual S2_C3L4_A2",
        coralAuto(
            rc,
            new AutoNode(3, Side.Right, 4, HumanPlayer.DontPickup, PrePosition.NearEnd, true),
            new AutoNode(2, Side.Algae, -1, HumanPlayer.DontPickup, PrePosition.None, false)));
    autoChooser.addOption(
        "Manual S2_C3L4_A4",
        coralAuto(
            rc,
            new AutoNode(3, Side.Right, 4, HumanPlayer.DontPickup, PrePosition.NearEnd, true),
            new AutoNode(4, Side.Algae, -1, HumanPlayer.DontPickup, PrePosition.None, false)));
  }

  public enum Side {
    Right,
    Algae,
    Left
  }

  public enum HumanPlayer {
    Right,
    Left,
    DontPickup
  }

  public enum PrePosition {
    AtPathStart,
    NearEnd,
    None
  }

  public record AutoNode(
      int position,
      Side side,
      int level,
      HumanPlayer coralStation,
      PrePosition prePosition,
      boolean removeAlgae) {}
  ;

  public static Command coralAuto(RobotContainer rc, AutoNode... nodes) {
    Command cmd = Commands.none();

    for (AutoNode node : nodes) {
      List<PathData> paths =
          switch (node.side()) {
            case Right -> PathfindingCommands.BLUE_CORAL_POSES_RIGHT;
            case Algae -> PathfindingCommands.BLUE_ALGAE_POSES;
            case Left -> PathfindingCommands.BLUE_CORAL_POSES_LEFT;
          };

      PathData drivePath = paths.get(node.position());

      if (node.side() == Side.Right || node.side() == Side.Left) {
        // Score coral command
        Command score =
            switch (node.level()) {
              case 2 ->
                  ReefScapeCommands.Coral.scoreCoralLevel2(
                      rc.elevator, rc.endEffector, rc.coralIntake);
              case 3 ->
                  ReefScapeCommands.Coral.scoreCoralLevel3(
                      rc.elevator, rc.endEffector, rc.coralIntake);
              case 4 ->
                  ReefScapeCommands.Coral.scoreCoralLevel4(
                      rc.elevator, rc.endEffector, rc.coralIntake);
              default -> throw new RuntimeException("No coral level " + node.level());
            };
        score = new HoldLastPathPlannerPoseCommand(rc.drive).withDeadline(score);

        // Preposition coral command
        Command preScore =
            switch (node.level()) {
              case 2 -> ReefScapeCommands.Coral.positionCoralLevel2(rc.elevator, rc.endEffector);
              case 3 -> ReefScapeCommands.Coral.positionCoralLevel3(rc.elevator, rc.endEffector);
              case 4 -> ReefScapeCommands.Coral.positionCoralLevel4(rc.elevator, rc.endEffector);
              default -> throw new RuntimeException("No coral level " + node.level());
            };

        Command driveCommand = PathfindingCommands.commandForPath(rc.drive, drivePath);

        // Modify drive command for prepositioning
        switch (node.prePosition()) {
          case AtPathStart -> {
            driveCommand = driveCommand.alongWith(preScore);
          }
          case NearEnd -> {
            driveCommand =
                driveCommand.deadlineFor(
                    Commands.waitUntil(
                            () -> {
                              Pose2d targetPose = drivePath.start();

                              // Flip the current pose onto the blue alliance
                              if (AutoBuilder.shouldFlip()) {
                                targetPose = FlippingUtil.flipFieldPose(targetPose);
                              }

                              return rc.drive
                                      .getPose()
                                      .getTranslation()
                                      .getDistance(targetPose.getTranslation())
                                  < 0.5;
                            })
                        .andThen(preScore));
          }
          case None -> {}
        }

        // Add drive to coral and score commands to the auto
        cmd = cmd.andThen(driveCommand, score);

        // Add command to remove algae after scoring coral
        if (node.removeAlgae()) {
          Command removeAlgae;
          if (node.position() % 2 == 0) {
            if (node.level() < 4) {
              throw new RuntimeException("Can not pickup L3 algae from level " + node.level());
            }

            removeAlgae =
                ReefScapeCommands.Algae.loadAlgaeAfterCoralLevel3(
                    rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake);
          } else {
            if (node.level() < 3) {
              throw new RuntimeException("Can not pickup L2 algae from level " + node.level());
            }

            removeAlgae =
                ReefScapeCommands.Algae.loadAlgaeAfterCoralLevel2(
                    rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake);
          }

          // Add remove algae command to auto
          cmd = cmd.andThen(removeAlgae);
        }

        // If this is the last node, we shouldn't go back to the human player station
        boolean last = node == nodes[nodes.length - 1];
        if (last || node.coralStation() == HumanPlayer.DontPickup) {
          continue;
        }

        List<PathData> hpPaths =
            switch (node.coralStation()) {
              case Right -> PathfindingCommands.BLUE_HUMAN_PLAYER_POSES_RIGHT;
              case Left -> PathfindingCommands.BLUE_HUMAN_PLAYER_POSES_LEFT;
              default -> null;
            };

        // Add command to go to human player station
        Command pickup =
            PathfindingCommands.driveToNearest(rc.drive, hpPaths)
                .andThen(new HoldLastPathPlannerPoseCommand(rc.drive))
                .withDeadline(
                    ReefScapeCommands.Coral.loadCoral(rc.elevator, rc.endEffector, rc.coralIntake));

        cmd = cmd.andThen(pickup);
      } else if (node.side() == Side.Algae) {
        Command driveCommand =
            AutoBuilder.pathfindToPoseFlipped(drivePath.start(), PathfindingCommands.CONSTRAINTS);

        Command removeAlgae =
            node.position() % 2 == 0
                ? ReefScapeCommands.Algae.loadAlgaeLevel3(
                    rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake)
                : ReefScapeCommands.Algae.loadAlgaeLevel2(
                    rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake);

        // Add drive to algae and remove commands to auto
        cmd = cmd.andThen(driveCommand, removeAlgae);
      } else {
        throw new RuntimeException("Unknown Side " + node.side());
      }
    }

    return cmd;
  }
}
