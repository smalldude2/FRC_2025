package frc.robot.platforms.reefscape2025.sibling.commands;

import static edu.wpi.first.units.Units.Centimeters;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.platforms.reefscape2025.sibling.commands.PathfindingCommands.PathData;
import frc.robot.platforms.reefscape2025.sibling.commands.hold_pose.HoldAdvancePoseCommand;
import frc.robot.platforms.reefscape2025.sibling.commands.hold_pose.HoldLastPathPlannerPoseCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.algae.AlgaeIntake;
import frc.robot.subsystems.intake.coral.CoralIntake;
import frc.robot.subsystems.intake.end_effector.EndEffector;
import java.util.List;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class ManualAuto {

  public static void generateManualAutos(
      Drive drive,
      Elevator elevator,
      EndEffector endEffector,
      CoralIntake coralIntake,
      AlgaeIntake algaeIntake,
      LoggedDashboardChooser<Command> autoChooser) {

    autoChooser.addOption(
        "Manual S3_C2L4_C0L4",
        coralAuto(
            drive,
            elevator,
            endEffector,
            coralIntake,
            algaeIntake,
            new AutoNode(2, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
            new AutoNode(0, Side.Right, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
            new AutoNode(0, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false)));

    autoChooser.addOption(
        "Manual S1_C4L4_C0L4",
        coralAuto(
            drive,
            elevator,
            endEffector,
            coralIntake,
            algaeIntake,
            new AutoNode(4, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
            new AutoNode(0, Side.Left, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
            new AutoNode(0, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false)));

    autoChooser.addOption(
        "Manual S3_Push_C2L2_C0L4",
        new HoldAdvancePoseCommand(
                drive, new Transform2d(Centimeters.zero(), Centimeters.of(40), Rotation2d.kZero))
            .withTimeout(1.0)
            .andThen(
                coralAuto(
                    drive,
                    elevator,
                    endEffector,
                    coralIntake,
                    algaeIntake,
                    new AutoNode(2, Side.Left, 2, HumanPlayer.Right, PrePosition.NearEnd, false),
                    new AutoNode(0, Side.Right, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
                    new AutoNode(0, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false))));

    autoChooser.addOption(
        "Manual S1_Push_C4L2_C0L4",
        new HoldAdvancePoseCommand(
                drive, new Transform2d(Centimeters.zero(), Centimeters.of(-40), Rotation2d.kZero))
            .withTimeout(1.0)
            .andThen(
                coralAuto(
                    drive,
                    elevator,
                    endEffector,
                    coralIntake,
                    algaeIntake,
                    new AutoNode(4, Side.Right, 2, HumanPlayer.Left, PrePosition.NearEnd, false),
                    new AutoNode(0, Side.Left, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
                    new AutoNode(0, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false))));

    autoChooser.addOption(
        "Manual S3_C2L4_C1L4",
        coralAuto(
            drive,
            elevator,
            endEffector,
            coralIntake,
            algaeIntake,
            new AutoNode(2, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
            new AutoNode(1, Side.Right, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
            new AutoNode(1, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false)));

    autoChooser.addOption(
        "Manual S1_C4L4_C5L4",
        coralAuto(
            drive,
            elevator,
            endEffector,
            coralIntake,
            algaeIntake,
            new AutoNode(4, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
            new AutoNode(5, Side.Left, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
            new AutoNode(5, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false)));

    autoChooser.addOption(
        "Manual S3_Push_C2L2_C1L4",
        new HoldAdvancePoseCommand(
                drive, new Transform2d(Centimeters.zero(), Centimeters.of(40), Rotation2d.kZero))
            .withTimeout(1.0)
            .andThen(
                coralAuto(
                    drive,
                    elevator,
                    endEffector,
                    coralIntake,
                    algaeIntake,
                    new AutoNode(2, Side.Left, 2, HumanPlayer.Right, PrePosition.NearEnd, false),
                    new AutoNode(1, Side.Right, 4, HumanPlayer.Right, PrePosition.NearEnd, false),
                    new AutoNode(1, Side.Left, 4, HumanPlayer.Right, PrePosition.NearEnd, false))));

    autoChooser.addOption(
        "Manual S1_Push_C4L2_C5L4",
        new HoldAdvancePoseCommand(
                drive, new Transform2d(Centimeters.zero(), Centimeters.of(-40), Rotation2d.kZero))
            .withTimeout(1.0)
            .andThen(
                coralAuto(
                    drive,
                    elevator,
                    endEffector,
                    coralIntake,
                    algaeIntake,
                    new AutoNode(4, Side.Right, 2, HumanPlayer.Left, PrePosition.NearEnd, false),
                    new AutoNode(5, Side.Left, 4, HumanPlayer.Left, PrePosition.NearEnd, false),
                    new AutoNode(5, Side.Right, 4, HumanPlayer.Left, PrePosition.NearEnd, false))));

    autoChooser.addOption(
        "Manual S2_C3L4",
        coralAuto(
            drive,
            elevator,
            endEffector,
            coralIntake,
            algaeIntake,
            new AutoNode(3, Side.Right, 4, HumanPlayer.DontPickup, PrePosition.NearEnd, true)));
    autoChooser.addOption(
        "Manual S2_C3L4_A2",
        coralAuto(
            drive,
            elevator,
            endEffector,
            coralIntake,
            algaeIntake,
            new AutoNode(3, Side.Right, 4, HumanPlayer.DontPickup, PrePosition.NearEnd, true),
            new AutoNode(2, Side.Algae, -1, HumanPlayer.DontPickup, PrePosition.None, false)));
    autoChooser.addOption(
        "Manual S2_C3L4_A4",
        coralAuto(
            drive,
            elevator,
            endEffector,
            coralIntake,
            algaeIntake,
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

  public static Command coralAuto(
      Drive drive,
      Elevator elevator,
      EndEffector endEffector,
      CoralIntake coralIntake,
      AlgaeIntake algaeIntake,
      AutoNode... nodes) {
    Command cmd = Commands.none();

    for (AutoNode node : nodes) {
      List<PathData> paths =
          switch (node.side()) {
            case Right -> PathfindingCommands.BLUE_CORAL_POSES_RIGHT_L4;
            case Algae -> PathfindingCommands.BLUE_ALGAE_POSES;
            case Left -> PathfindingCommands.BLUE_CORAL_POSES_LEFT_L4;
          };

      PathData drivePath = paths.get(node.position());

      if (node.side() == Side.Right || node.side() == Side.Left) {
        // Score coral command
        Command score =
            switch (node.level()) {
              case 2 ->
                  ReefScapeCommands.Coral.scoreCoralLevel2(elevator, endEffector, coralIntake);
              case 3 ->
                  ReefScapeCommands.Coral.scoreCoralLevel3(elevator, endEffector, coralIntake);
              case 4 ->
                  ReefScapeCommands.Coral.scoreCoralLevel4(elevator, endEffector, coralIntake);
              default -> throw new RuntimeException("No coral level " + node.level());
            };
        score = new HoldLastPathPlannerPoseCommand(drive).withDeadline(score);

        // Preposition coral command
        Command preScore =
            switch (node.level()) {
              case 2 -> ReefScapeCommands.Coral.positionCoralLevel2(elevator, endEffector);
              case 3 -> ReefScapeCommands.Coral.positionCoralLevel3(elevator, endEffector);
              case 4 -> ReefScapeCommands.Coral.positionCoralLevel4(elevator, endEffector);
              default -> throw new RuntimeException("No coral level " + node.level());
            };

        Command driveCommand = PathfindingCommands.commandForPath(drive, drivePath);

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

                              return drive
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
                    drive, elevator, endEffector, algaeIntake);
          } else {
            if (node.level() < 3) {
              throw new RuntimeException("Can not pickup L2 algae from level " + node.level());
            }

            removeAlgae =
                ReefScapeCommands.Algae.loadAlgaeAfterCoralLevel2(
                    drive, elevator, endEffector, algaeIntake);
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
            PathfindingCommands.driveToNearest(drive, hpPaths)
                .andThen(new HoldLastPathPlannerPoseCommand(drive))
                .withDeadline(
                    ReefScapeCommands.Coral.loadCoral(elevator, endEffector, coralIntake));

        cmd = cmd.andThen(pickup);
      } else if (node.side() == Side.Algae) {
        Command driveCommand =
            AutoBuilder.pathfindToPoseFlipped(drivePath.start(), PathfindingCommands.CONSTRAINTS);

        Command removeAlgae =
            node.position() % 2 == 0
                ? ReefScapeCommands.Algae.loadAlgaeLevel3(drive, elevator, endEffector, algaeIntake)
                : ReefScapeCommands.Algae.loadAlgaeLevel2(
                    drive, elevator, endEffector, algaeIntake);

        // Add drive to algae and remove commands to auto
        cmd = cmd.andThen(driveCommand, removeAlgae);
      } else {
        throw new RuntimeException("Unknown Side " + node.side());
      }
    }

    return cmd;
  }
}
