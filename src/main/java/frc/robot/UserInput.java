package frc.robot;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.IntakeCoralCommand;
import frc.robot.commands.PathfindingCommands;
import frc.robot.commands.ReefScapeCommands;
import frc.robot.subsystems.climber.ClimberConstants;
import frc.robot.util.Elastic;
import frc.robot.util.Elastic.Notification.NotificationLevel;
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
                () -> -driveController.getRightX(),
                () -> driveController.leftBumper().getAsBoolean())
            .withName("Drive Joysticks"));

    // Switch to X pattern when X button is pressed
    // driveController.x().onTrue(Commands.runOnce(rc.drive::stopWithX, rc.drive));
    driveController.leftTrigger().whileTrue(rc.coralEffector.intakeCommand());

    // Reset gyro to 0deg when B button is pressed
    driveController.back().onTrue(DriveCommands.resetOdometryYaw(rc.drive));
    driveController.start().onTrue(DriveCommands.resetOdometryYaw(rc.drive));
    driveController.povUp().whileTrue(rc.siblingElevator.homingCommand());
    driveController.povRight().whileTrue(rc.siblingElevator.moveToPosition(5));
    driveController.povDown().whileTrue(rc.siblingElevator.moveToPosition(10));
    driveController.povLeft().whileTrue(rc.siblingElevator.moveToPosition(15));
    // driveController.povUp().whileTrue(rc.elevator.advanceWhileCommand(Meters.of(0.1)));
    // driveController.povDown().whileTrue(rc.elevator.advanceWhileCommand(Meters.of(-0.1)));
    // driveController.povLeft().whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(0.1)));
    // driveController.povRight().whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(-0.1)));

    // driveController.rightTrigger().whileTrue(rc.climber.extendCommand());
    // driveController.leftTrigger().whileTrue(rc.climber.retractCommand());

    // Distributed ground intake commands on the drivecontroller for testing purposes (overrid
    // climber commands)

    // Ground intake test commands
    driveController.rightTrigger().whileTrue(new IntakeCoralCommand(rc.groundIntake, rc.indexer));
    driveController.a().whileTrue(rc.groundIntake.ExtendIntakeCommand(15));
    driveController.b().whileTrue(rc.groundIntake.HomeIntakeCommand());
    driveController.rightBumper().whileTrue(rc.coralEffector.reverseCommand());
    // driveController
    //     .rightBumper() // human player station
    //     .whileTrue(
    //         ReefScapeCommands.Coral.goToHumanPlayerAndIntake(
    //             rc.drive, rc.elevator, rc.endEffector, rc.coralIntake));
    // Sibling climber commands
    driveController.x().whileTrue(rc.siblingClimber.ExtendClimberCommand());
    driveController.y().whileTrue(rc.siblingClimber.RetractClimberCommand());
    //driveController.leftTrigger().whileTrue(rc.siblingClimber.IntakeClimberCommand());

    driveController
        .rightBumper() // human player station
        .whileTrue(
            ReefScapeCommands.Coral.goToHumanPlayerAndIntake(
                rc.drive, rc.elevator, rc.endEffector, rc.coralIntake));
    var climbNotif = new Elastic.Notification(NotificationLevel.INFO, "Auto Climb Good", "");
    driveController
        .a()
        .whileTrue(
            rc.climber
                .goToCommand(ClimberConstants.climbPosition)
                .alongWith(rc.endEffector.goToCommand(Radians.of(-0.88)))
                .finallyDo(() -> Elastic.sendNotification(climbNotif)));
    driveController.b().onTrue(rc.elevator.homeCommand());
  }

  public static void configureOperatorButtonBindings(
      RobotContainer rc, SmartHID operatorController) {

    // Coral scoring positions
    operatorController
        .button(9)
        .whileTrue(
            ReefScapeCommands.Coral.scoreCoralLevel4(rc.elevator, rc.endEffector, rc.coralIntake));
    operatorController
        .button(8)
        .whileTrue(
            ReefScapeCommands.Coral.scoreCoralLevel3(rc.elevator, rc.endEffector, rc.coralIntake));
    operatorController
        .button(7)
        .whileTrue(
            ReefScapeCommands.Coral.scoreCoralLevel2(rc.elevator, rc.endEffector, rc.coralIntake));
    operatorController
        .button(6)
        .whileTrue(ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector));

    // Drive to coral reef position
    operatorController.button(4).whileTrue(PathfindingCommands.driveToNearestCoralRight(rc.drive));
    operatorController.button(5).whileTrue(PathfindingCommands.driveToNearestCoralLeft(rc.drive));

    // Pickup coral from human player station
    operatorController
        .button(3)
        .whileTrue(
            ReefScapeCommands.Coral.goToHumanPlayerAndIntake(
                rc.drive, rc.elevator, rc.endEffector, rc.coralIntake));

    // Remove algae
    operatorController
        .button(2)
        .whileTrue(
            ReefScapeCommands.Algae.loadAlgaeLevel3(
                rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));
    operatorController
        .button(1)
        .whileTrue(
            ReefScapeCommands.Algae.loadAlgaeLevel2(
                rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));

    // Remove algae after coral score
    operatorController
        .button(11)
        .whileTrue(
            ReefScapeCommands.Algae.loadAlgaeAfterCoralLevel3(
                rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));
    operatorController
        .button(10)
        .whileTrue(
            ReefScapeCommands.Algae.loadAlgaeAfterCoralLevel2(
                rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));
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
