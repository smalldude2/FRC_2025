package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.PathfindingCommands;
import frc.robot.commands.ReefCommands;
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

    driveController
        .povUp()
        .whileTrue(
            Commands.run(
                () -> rc.elevator.setHeight(rc.elevator.getHeight().plus(Meters.of(0.1))),
                rc.elevator));
    driveController
        .povDown()
        .whileTrue(
            Commands.run(
                () -> rc.elevator.setHeight(rc.elevator.getHeight().minus(Meters.of(0.1))),
                rc.elevator));
    driveController
        .povLeft()
        .whileTrue(
            Commands.run(
                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().plus(Radians.of(0.1))),
                rc.endEffector));
    driveController
        .povRight()
        .whileTrue(
            Commands.run(
                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().minus(Radians.of(0.1))),
                rc.endEffector));

    // driveController.leftBumper().whileTrue(rc.algaeIntake.intakeCommand());
    // driveController.rightBumper().whileTrue(rc.algaeIntake.ejectCommand());
    // driveController.leftTrigger().whileTrue(rc.coralIntake.intakeCommand());
    // driveController.rightTrigger().whileTrue(rc.coralIntake.ejectCommand());
    driveController.leftBumper().whileTrue(rc.climber.extendArmCommand());
    driveController.rightBumper().whileTrue(rc.climber.extendSpearCommand());
    driveController.leftTrigger().whileTrue(rc.climber.retractArmCommand());
    driveController.rightTrigger().whileTrue(rc.climber.retractSpearCommand());
  }

  public static void configureOperatorButtonBindings(
      RobotContainer rc, SmartHID operatorController) {

    // operatorController.button(9).whileTrue(rc.elevator.goToCommand(Meters.of(1.08)));
    operatorController
        .button(9)
        .whileTrue(
            ReefCommands.scoreCoral(
                Inches.of(45), Degrees.of(70), rc.elevator, rc.endEffector, rc.coralIntake));
    operatorController.button(8).whileTrue(rc.elevator.goToCommand(Meters.of(.446)));
    operatorController
        .button(7)
        .whileTrue(
            ReefCommands.scoreCoral(
                Meters.of(0.096), Radians.of(1.2), rc.elevator, rc.endEffector, rc.coralIntake));
    operatorController.button(6).whileTrue(rc.elevator.goToCommand(Meters.of(.0)));
    operatorController
        .button(10)
        .whileTrue(
            rc.elevator
                .goToCommand(Meters.of(.0))
                .andThen(rc.endEffector.goToCommand(Radians.of(1.8)))
                .andThen(rc.coralIntake.ejectCommand()));
    operatorController.button(4).whileTrue(PathfindingCommands.driveToNearestCoralRight(rc.drive));
    operatorController.button(5).whileTrue(PathfindingCommands.driveToNearestCoralLeft(rc.drive));
  }

  public static void configureOperatorOverrideButtonBindings(
      RobotContainer rc, SmartHID operatorOverrideController) {
    operatorOverrideController.button(3).whileTrue(rc.algaeIntake.intakeCommand());
    operatorOverrideController.button(4).whileTrue(rc.algaeIntake.ejectCommand());
    operatorOverrideController.button(1).whileTrue(rc.coralIntake.intakeCommand());
    operatorOverrideController.button(2).whileTrue(rc.coralIntake.ejectCommand());
    operatorOverrideController
        .button(9)
        .whileTrue(
            Commands.run(
                () -> rc.elevator.setHeight(rc.elevator.getHeight().plus(Meters.of(0.1))),
                rc.elevator));
    operatorOverrideController
        .button(10)
        .whileTrue(
            Commands.run(
                () -> rc.elevator.setHeight(rc.elevator.getHeight().minus(Meters.of(0.1))),
                rc.elevator));

    operatorOverrideController
        .button(5)
        .whileTrue(
            Commands.run(
                () -> rc.elevator.setHeight(rc.elevator.getHeight().plus(Meters.of(0.01))),
                rc.elevator));
    operatorOverrideController
        .button(6)
        .whileTrue(
            Commands.run(
                () -> rc.elevator.setHeight(rc.elevator.getHeight().minus(Meters.of(0.01))),
                rc.elevator));

    operatorOverrideController
        .button(12)
        .whileTrue(
            Commands.run(
                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().plus(Degrees.of(5))),
                rc.endEffector));
    operatorOverrideController
        .button(11)
        .whileTrue(
            Commands.run(
                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().minus(Degrees.of(5))),
                rc.endEffector));
    operatorOverrideController
        .button(8)
        .whileTrue(
            Commands.run(
                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().plus(Degrees.of(0.5))),
                rc.endEffector));
    operatorOverrideController
        .button(7)
        .whileTrue(
            Commands.run(
                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().minus(Degrees.of(0.5))),
                rc.endEffector));
  }
}
