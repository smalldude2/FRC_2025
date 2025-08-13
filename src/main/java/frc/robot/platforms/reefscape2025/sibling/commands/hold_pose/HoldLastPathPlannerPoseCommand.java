package frc.robot.platforms.reefscape2025.sibling.commands.hold_pose;

import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.subsystems.drive.Drive;

public class HoldLastPathPlannerPoseCommand extends HoldPoseCommand {
  public HoldLastPathPlannerPoseCommand(Drive drive) {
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
