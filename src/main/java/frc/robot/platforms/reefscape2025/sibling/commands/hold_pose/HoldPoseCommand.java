package frc.robot.platforms.reefscape2025.sibling.commands.hold_pose;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;

public class HoldPoseCommand extends Command {
  protected final Drive drive;
  protected PPHolonomicDriveController controller =
      new PPHolonomicDriveController(
          new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(3.0, 0.0, 0.0));
  protected PathPlannerTrajectoryState goal;

  public HoldPoseCommand(Drive drive, PathPlannerTrajectoryState goal) {
    this.drive = drive;
    this.goal = goal;
    addRequirements(drive);
  }

  public HoldPoseCommand(Drive drive) {
    this(drive, null);
  }

  public HoldPoseCommand withPose(Pose2d pose) {
    goal = new PathPlannerTrajectoryState();
    goal.pose = pose;

    return this;
  }

  @Override
  public void initialize() {
    controller.reset(drive.getPose(), drive.getChassisSpeeds());
  }

  @Override
  public void execute() {
    if (goal == null) {
      return;
    }

    ChassisSpeeds speeds = controller.calculateRobotRelativeSpeeds(drive.getPose(), goal);

    // Minimum speed thresholds
    if (Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) < 0.03) {
      speeds.vxMetersPerSecond = 0.0;
      speeds.vyMetersPerSecond = 0.0;
    }
    if (Math.abs(speeds.omegaRadiansPerSecond) < 0.02) {
      speeds.omegaRadiansPerSecond = 0.0;
    }

    drive.runVelocity(speeds);
  }

  @Override
  public boolean isFinished() {
    return goal == null;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }
}
