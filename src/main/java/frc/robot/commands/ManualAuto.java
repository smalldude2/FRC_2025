package frc.robot.commands;

import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotContainer;
import frc.robot.commands.hold_pose.HoldLastPathPlannerPoseCommand;
import java.util.List;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class ManualAuto {

  public static void generateManualAutos(
      RobotContainer rc, LoggedDashboardChooser<Command> autoChooser) {
    autoChooser.addOption(
        "Manual L2x3",
        coralAuto(
            rc,
            new AutoNode(2, Side.Left, 2, 0, true),
            new AutoNode(0, Side.Right, 2, 0, true),
            new AutoNode(0, Side.Left, 2, 0, true)));
  }

  public enum Side {
    Right,
    Left
  }

  public record AutoNode(
      int position, Side side, int level, int coralStation, boolean prePosition) {}
  ;

  public static Command coralAuto(RobotContainer rc, AutoNode... nodes) {
    Command cmd = Commands.none();

    for (AutoNode node : nodes) {
      List<PathPlannerPath> paths =
          switch (node.side()) {
            case Right -> PathfindingCommands.BLUE_CORAL_POSES_RIGHT;
            case Left -> PathfindingCommands.BLUE_CORAL_POSES_LEFT;
          };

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

      Command preScore =
          switch (node.level()) {
            case 2 -> ReefScapeCommands.Coral.positionCoralLevel2(rc.elevator, rc.endEffector);
            case 3 -> ReefScapeCommands.Coral.positionCoralLevel3(rc.elevator, rc.endEffector);
            case 4 -> ReefScapeCommands.Coral.positionCoralLevel4(rc.elevator, rc.endEffector);
            default -> throw new RuntimeException("No coral level " + node.level());
          };

      Command driveCommand =
          PathfindingCommands.commandForPath(rc.drive, paths.get(node.position()));
      if (node.prePosition()) {
        driveCommand = driveCommand.alongWith(preScore);
      }

      Command scoreCommand = new HoldLastPathPlannerPoseCommand(rc.drive).withDeadline(score);

      Command pickup =
          PathfindingCommands.commandForPath(
                  rc.drive, PathfindingCommands.BLUE_HUMAN_PLAYER_POSES.get(node.coralStation()))
              .andThen(new HoldLastPathPlannerPoseCommand(rc.drive))
              .withDeadline(
                  ReefScapeCommands.Coral.loadCoral(rc.elevator, rc.endEffector, rc.coralIntake));

      cmd = cmd.andThen(driveCommand).andThen(scoreCommand).andThen(pickup);
    }

    return cmd;
  }
}
