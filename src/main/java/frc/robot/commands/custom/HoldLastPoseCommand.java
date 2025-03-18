package frc.robot.commands.custom;

import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.subsystems.drive.Drive;

public class HoldLastPoseCommand extends GoToPoseCommand {
  public HoldLastPoseCommand(Drive drive) {
    super(drive, null);
  }

  @Override
  public void initialize() {
    var target = drive.getLastTrajTarget();

    if (target.isPresent()) {
      goal = new PathPlannerTrajectoryState();
      goal.pose = target.get();
    } else {
      goal = null;
      return;
    }
  }
}
