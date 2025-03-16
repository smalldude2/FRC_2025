package frc.robot.commands;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;

public class HoldLastPose extends Command {
  private final Drive drive;
  private final PPHolonomicDriveController controller =
      new PPHolonomicDriveController(
          new PIDConstants(3.0, 0.0, 0.0), new PIDConstants(3.0, 0.0, 0.0));
  private PathPlannerTrajectoryState goal;

  public HoldLastPose(Drive drive) {
    this.drive = drive;
    addRequirements(drive);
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
