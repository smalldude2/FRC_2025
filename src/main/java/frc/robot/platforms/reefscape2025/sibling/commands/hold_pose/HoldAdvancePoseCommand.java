package frc.robot.platforms.reefscape2025.sibling.commands.hold_pose;

import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.geometry.Transform2d;
import frc.robot.subsystems.drive.Drive;

public class HoldAdvancePoseCommand extends HoldPoseCommand {
  private final Transform2d delta;

  public HoldAdvancePoseCommand(Drive drive, Transform2d delta) {
    super(drive, null);

    this.delta = delta;
  }

  @Override
  public void initialize() {
    var target = drive.getPose().transformBy(delta);

    goal = new PathPlannerTrajectoryState();
    goal.pose = target;
  }
}
