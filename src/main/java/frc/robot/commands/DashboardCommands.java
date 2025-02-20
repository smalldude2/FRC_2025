package frc.robot.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;

public class DashboardCommands {
  public static void registerDashboardCommands(RobotContainer rc) {
    SmartDashboard.putData("Command Scheduler", CommandScheduler.getInstance());

    SmartDashboard.putData(
        "Command/NearestCoralRight", PathfindingCommands.driveToNearestCoralRight(rc.drive));
    SmartDashboard.putData(
        "Command/NearestCoralLeft", PathfindingCommands.driveToNearestCoralLeft(rc.drive));
    SmartDashboard.putData(
        "Command/NearestAlgae", PathfindingCommands.driveToNearestAlgae(rc.drive));
    SmartDashboard.putData(
        "Command/NearestHumanPlayer", PathfindingCommands.driveToNearestHumanPlayer(rc.drive));
    SmartDashboard.putData(
        "Command/NearestProcessor", PathfindingCommands.driveToNearestProcessor(rc.drive));
  }
}
