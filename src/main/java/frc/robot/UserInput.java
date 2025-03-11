package frc.robot;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.PathfindingCommands;
import frc.robot.commands.ReefScapeCommands;
import frc.robot.util.hid.SmartHID;
import frc.robot.util.hid.SmartHIDXbox;

public class UserInput {
  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  public static void configureDriverButtonBindings(
      RobotContainer rc, SmartHIDXbox driveController) {
    // Default command, normal field-relative drive
    rc.drive.setDefaultCommand(
        DriveCommands.joystickDrive(
                rc.drive,
                () -> -driveController.getLeftY(),
                () -> -driveController.getLeftX(),
                () -> -driveController.getRightX())
            .withName("Drive Joysticks"));

    // Switch to X pattern when X button is pressed
    driveController.x().onTrue(Commands.runOnce(rc.drive::stopWithX, rc.drive));

    // Reset gyro to 0deg when B button is pressed
    driveController.b().onTrue(DriveCommands.resetOdometryYaw(rc.drive));
    driveController.back().onTrue(DriveCommands.resetOdometryYaw(rc.drive));
    driveController.start().onTrue(DriveCommands.resetOdometryYaw(rc.drive));

    driveController.povUp().whileTrue(rc.elevator.advanceWhileCommand(Meters.of(0.1)));
    driveController.povDown().whileTrue(rc.elevator.advanceWhileCommand(Meters.of(-0.1)));
    driveController.povLeft().whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(0.1)));
    driveController.povRight().whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(-0.1)));

    driveController.rightTrigger().whileTrue(rc.climber.extendCommand());
    driveController.leftTrigger().whileTrue(rc.climber.retractCommand());
    driveController
        .rightBumper() // human player station
        .whileTrue(
            ReefScapeCommands.goToHumanPlayer(
                rc.drive, rc.elevator, rc.endEffector, rc.coralIntake));
  }

  public static void configureOperatorButtonBindings(
      RobotContainer rc, SmartHID operatorController) {

    // operatorController.button(9).whileTrue(rc.elevator.goToCommand(Meters.of(1.08)));
    operatorController // level 4
        .button(9)
        .whileTrue(
            ReefScapeCommands.Coral.scoreCoralLevel4(rc.elevator, rc.endEffector, rc.coralIntake));
    operatorController // level 3
        .button(8)
        .whileTrue(
            ReefScapeCommands.Coral.scoreCoralLevel3(rc.elevator, rc.endEffector, rc.coralIntake));
    operatorController // l2
        .button(7)
        .whileTrue(
            ReefScapeCommands.Coral.scoreCoralLevel2(rc.elevator, rc.endEffector, rc.coralIntake));
    operatorController
        .button(6)
        .whileTrue(ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector));
    operatorController
        .button(10) // human player station
        .whileTrue(
            ReefScapeCommands.goToHumanPlayer(
                rc.drive, rc.elevator, rc.endEffector, rc.coralIntake));
    operatorController // level 3 algae
        .button(2)
        .whileTrue(
            ReefScapeCommands.Algae.scoreAlgaeLevel3(rc.elevator, rc.endEffector, rc.algaeIntake));
    operatorController // level 2 algae
        .button(1)
        .whileTrue(
            ReefScapeCommands.Algae.scoreAlgaeLevel2(rc.elevator, rc.endEffector, rc.algaeIntake));

    operatorController.button(4).whileTrue(PathfindingCommands.driveToNearestCoralRight(rc.drive));
    operatorController.button(5).whileTrue(PathfindingCommands.driveToNearestCoralLeft(rc.drive));
    operatorController.button(11).whileTrue(PathfindingCommands.driveToNearestAlgae(rc.drive));
    operatorController // processor, maybe change tilt?
        .button(3)
        .whileTrue(
            PathfindingCommands.driveToNearestProcessor(rc.drive)
                .andThen(rc.algaeIntake.ejectCommand()));
  }

  public static void configureOperatorOverrideButtonBindings(
      RobotContainer rc, SmartHID operatorOverrideController) {

    // Intake overrides
    operatorOverrideController.button(3).whileTrue(rc.algaeIntake.intakeCommand());
    operatorOverrideController.button(4).whileTrue(rc.algaeIntake.ejectCommand());
    operatorOverrideController.button(1).whileTrue(rc.coralIntake.intakeCommand());
    operatorOverrideController.button(2).whileTrue(rc.coralIntake.ejectCommand());

    // Elevator Overrides
    operatorOverrideController.button(9).whileTrue(rc.elevator.advanceWhileCommand(Meters.of(0.1)));
    operatorOverrideController
        .button(10)
        .whileTrue(rc.elevator.advanceWhileCommand(Meters.of(-0.1)));
    operatorOverrideController
        .button(5)
        .whileTrue(rc.elevator.advanceWhileCommand(Meters.of(0.01)));
    operatorOverrideController
        .button(6)
        .whileTrue(rc.elevator.advanceWhileCommand(Meters.of(-0.01)));

    // EndEffector Overrides
    operatorOverrideController
        .button(12)
        .whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(0.1)));
    operatorOverrideController
        .button(11)
        .whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(-0.1)));
    operatorOverrideController
        .button(8)
        .whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(0.01)));
    operatorOverrideController
        .button(7)
        .whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(-0.01)));
  }
}
