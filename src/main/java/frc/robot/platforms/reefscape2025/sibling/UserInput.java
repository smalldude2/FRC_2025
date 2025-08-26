package frc.robot.platforms.reefscape2025.sibling;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.platforms.reefscape2025.sibling.commands.DriveCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.PathfindingCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.SiblingReefscapeCommands;
import frc.robot.util.hid.SmartHID;
import frc.robot.util.hid.SmartHIDXbox;

public class UserInput {
  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  public static void configureDriverButtonBindings(Robot rc, SmartHIDXbox driveController) {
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

    // Reset gyro to 0deg when B button is pressed
    driveController.back().onTrue(DriveCommands.resetOdometryYaw(rc.drive));
    driveController.start().onTrue(DriveCommands.resetOdometryYaw(rc.drive));
    driveController.a().onTrue(rc.indexer.IndexCommand());

    driveController.leftTrigger().whileTrue(rc.siblingClimber.ExtendClimberCommand());
    driveController.rightTrigger().whileTrue(rc.siblingClimber.RetractClimberCommand());
    driveController.rightBumper().whileTrue(rc.siblingClimber.IntakeClimberCommand());
  }

  public static void configureOperatorButtonBindings(Robot rc, SmartHID operatorController) {

    // Ground Intake Commands
    operatorController.button(1).whileTrue(rc.groundIntake.HomeIntakeCommand());
    operatorController.button(2).whileTrue(rc.groundIntake.ExtendIntakeCommand());
    // operatorController
    // .button(3)
    // .whileTrue(
    // new IntakeCoralCommand(
    // rc.groundIntake,
    // rc.indexer,
    // rc.siblingElevator,
    // rc.endEffectorArm,
    // rc.endEffectorIntake));

    operatorController
        .button(3)
        .whileTrue(
            SiblingReefscapeCommands.Coral.intakeCoral(
                rc.indexer,
                rc.groundIntake,
                rc.siblingElevator,
                rc.endEffectorArm,
                rc.endEffectorIntake));
    // Elevator Commands
    operatorController.button(4).whileTrue(rc.siblingElevator.HomingCommand());

    operatorController
        .button(5)
        .whileTrue(SiblingReefscapeCommands.Coral.rotateShoulder(rc.endEffectorArm, 0.0, rc.groundIntake, rc.siblingClimber, rc.siblingElevator));

    operatorController
        .button(6)
        .whileTrue(
            SiblingReefscapeCommands.Coral.rotateShoulderReverse(
                rc.endEffectorArm, 150, rc.groundIntake, rc.siblingClimber, rc.siblingElevator));
    operatorController
        .button(7)
        .whileTrue(SiblingReefscapeCommands.Coral.moveElevator(rc.siblingElevator, 15.0));
    operatorController
        .button(8)
        .whileTrue(SiblingReefscapeCommands.Coral.moveElevator(rc.siblingElevator, 8.0));
    // operatorController
    // .button(5)
    // .whileTrue(
    // SiblingReefscapeCommands.Coral.positionCoralL1(rc.siblingElevator,
    // rc.endEffectorArm));
    // operatorController
    // .button(6)
    // .whileTrue(
    // SiblingReefscapeCommands.Coral.positionCoralL2(rc.siblingElevator,
    // rc.endEffectorArm));
    // operatorController
    // .button(7)
    // .whileTrue(
    // SiblingReefscapeCommands.Coral.positionCoralL3(rc.siblingElevator,
    // rc.endEffectorArm));
    // operatorController
    // .button(8)
    // .whileTrue(
    // SiblingReefscapeCommands.Coral.positionCoralL4(rc.siblingElevator,
    // rc.endEffectorArm));
    // operatorController
    // .button(7)
    // .whileTrue(new CoralScoringPositionCommand(rc.siblingElevator,
    // rc.endEffectorArm, "L4"));
    // operatorController
    // .button(8)
    // .whileTrue(new HomeElevatorAndEffectorCommand(rc.siblingElevator,
    // rc.endEffectorArm));
    // operatorController.button(6).whileTrue(rc.siblingElevator.MoveToPositionCommand(5));
    // operatorController.button(7).whileTrue(rc.siblingElevator.MoveToPositionCommand(10));
    // operatorController.button(8).whileTrue(rc.siblingElevator.MoveToPositionCommand(15));

    // End Effector Commands

    // operatorController.button(9).whileTrue(rc.endEffectorIntake.IntakeCommand());

    // operatorController.button(10).whileTrue(rc.endEffectorIntake.ReverseCommand());

    operatorController.button(9).whileTrue(PathfindingCommands.driveToNearestCoralRight(rc.drive));
    operatorController.button(10).whileTrue(rc.endEffectorIntake.IntakeCommandCoral());
    operatorController.button(11).whileTrue(rc.endEffectorIntake.ReverseCommandCoral());

    // Climber Commands
    operatorController.button(13).whileTrue(rc.siblingClimber.ExtendClimberCommand());
    operatorController.button(14).whileTrue(rc.siblingClimber.RetractClimberCommand());
    operatorController.button(15).whileTrue(rc.siblingClimber.IntakeClimberCommand());

    // rc.indexer));
    // Coral scoring positions
    // operatorController
    // .button(9)
    // .whileTrue(
    // ReefScapeCommands.Coral.scoreCoralLevel4(rc.elevator, rc.endEffector,
    // rc.coralIntake));
    // operatorController
    // .button(8)
    // .whileTrue(
    // ReefScapeCommands.Coral.scoreCoralLevel3(rc.elevator, rc.endEffector,
    // rc.coralIntake));
    // operatorController
    // .button(7)
    // .whileTrue(
    // ReefScapeCommands.Coral.scoreCoralLevel2(rc.elevator, rc.endEffector,
    // rc.coralIntake));
    // operatorController
    // .button(6)
    // .whileTrue(ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector));

    // // Drive to coral reef position
    // operatorController.button(4).whileTrue(PathfindingCommands.driveToNearestCoralRight(rc.drive));
    // operatorController.button(5).whileTrue(PathfindingCommands.driveToNearestCoralLeft(rc.drive));

    // // Pickup coral from human player station
    // operatorController
    // .button(3)
    // .whileTrue(
    // ReefScapeCommands.Coral.goToHumanPlayerAndIntake(
    // rc.drive, rc.elevator, rc.endEffector, rc.coralIntake));

    // // Remove algae
    // operatorController
    // .button(2)
    // .whileTrue(
    // ReefScapeCommands.Algae.loadAlgaeLevel3(
    // rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));
    // operatorController
    // .button(1)
    // .whileTrue(
    // ReefScapeCommands.Algae.loadAlgaeLevel2(
    // rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));

    // // Remove algae after coral score
    // operatorController
    // .button(11)
    // .whileTrue(
    // ReefScapeCommands.Algae.loadAlgaeAfterCoralLevel3(
    // rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));
    // operatorController
    // .button(10)
    // .whileTrue(
    // ReefScapeCommands.Algae.loadAlgaeAfterCoralLevel2(
    // rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));
  }

  // public static void configureOperatorOverrideButtonBindings(
  // RobotContainer rc, SmartHID operatorOverrideController) {

  // // Intake overrides
  // operatorOverrideController.button(3).whileTrue(rc.algaeIntake.intakeCommand());
  // operatorOverrideController.button(4).whileTrue(rc.algaeIntake.ejectCommand());
  // operatorOverrideController.button(1).whileTrue(rc.coralIntake.intakeCommand());
  // operatorOverrideController.button(2).whileTrue(rc.coralIntake.ejectCommand());

  // // Elevator Overrides
  //
  // operatorOverrideController.button(9).whileTrue(rc.elevator.advanceWhileCommand(Meters.of(0.1)));
  // operatorOverrideController
  // .button(10)
  // .whileTrue(rc.elevator.advanceWhileCommand(Meters.of(-0.1)));
  // operatorOverrideController
  // .button(5)
  // .whileTrue(rc.elevator.advanceWhileCommand(Meters.of(0.01)));
  // operatorOverrideController
  // .button(6)
  // .whileTrue(rc.elevator.advanceWhileCommand(Meters.of(-0.01)));

  // // EndEffector Overrides
  // operatorOverrideController
  // .button(12)
  // .whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(0.1)));
  // operatorOverrideController
  // .button(11)
  // .whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(-0.1)));
  // operatorOverrideController
  // .button(8)
  // .whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(0.01)));
  // operatorOverrideController
  // .button(7)
  // .whileTrue(rc.endEffector.advanceWhileCommand(Radians.of(-0.01)));
  // }
}
