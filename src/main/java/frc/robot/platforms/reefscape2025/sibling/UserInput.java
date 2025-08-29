package frc.robot.platforms.reefscape2025.sibling;

import static frc.robot.util.Log.logf;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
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
    // public static void configureDriverButtonBindings(Robot rc,
    // CommandXboxController driveController) {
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
    // driveController.povUp().whileTrue(rc.siblingClimber.ExtendClimberCommand(.25));
    // driveController.povDown().whileTrue(rc.siblingClimber.RetractClimberCommand1(0));
    driveController
        .povUp()
        .whileTrue(
            rc.siblingClimber
                .SetUnLock()
                .andThen(new WaitCommand(0.1))
                .andThen(rc.siblingClimber.Extend(.25)));
    driveController.povDown().whileTrue(rc.siblingClimber.Retract(0));
  }

  public static void configureOperatorButtonBindings(Robot rc, SmartHID operatorController) {

    // Ground Intake Commands
    operatorController.button(1).whileTrue(rc.groundIntake.HomeIntakeCommand());
    operatorController.button(2).whileTrue(rc.groundIntake.ExtendIntakeCommand());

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
        .whileTrue(
            SiblingReefscapeCommands.Coral.rotateShoulder(
                rc.endEffectorArm, 0.0, rc.groundIntake, rc.siblingClimber, rc.siblingElevator));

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

    operatorController.button(9).whileTrue(PathfindingCommands.driveToNearestCoralRight(rc.drive));

    operatorController.button(12).whileTrue(rc.siblingClimber.IntakeClimberCommand());
    operatorController.button(11).whileTrue(rc.siblingClimber.stopClimberCommand());
    // operatorController.button(10).whileTrue(rc.endEffectorIntake.IntakeCommandCoral());
    // operatorController.button(11).whileTrue(rc.endEffectorIntake.ReverseCommandCoral());

    // Climber Commands for new controller
    // operatorController.button(10).whileTrue(rc.siblingClimber.ExtendClimberCommand(.25));
    // operatorController.button(11).whileTrue(rc.siblingClimber.RetractClimberCommand(0));

    operatorController
        .axisGreaterThan(1, .8)
        .onTrue(
            new InstantCommand(
                new Runnable() {
                  public void run() {
                    logf("Hit Axis 1");
                  }
                }));

    operatorController
        .axisLessThan(1, -.8)
        .onTrue(
            new InstantCommand(
                new Runnable() {
                  public void run() {
                    logf("Hit Axis -1");
                  }
                }));

    operatorController
        .axisGreaterThan(0, .8)
        .onTrue(
            new InstantCommand(
                new Runnable() {
                  public void run() {
                    logf("Hit Axis 0");
                  }
                }));

    operatorController
        .axisLessThan(0, -.8)
        .onTrue(
            new InstantCommand(
                new Runnable() {
                  public void run() {
                    logf("Hit Axis -0");
                  }
                }));
    // operatorController.povRight().whileTrue(rc.siblingClimber.IntakeClimberCommand());

    // Climber commands for old controller (uncomment if using old operator
    // controller)
    // operatorController.button(13).whileTrue(rc.siblingClimber.ExtendClimberCommand(.25));
    // operatorController.button(14).whileTrue(rc.siblingClimber.RetractClimberCommand(0));
    // operatorController.button(15).whileTrue(rc.siblingClimber.IntakeClimberCommand());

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

  public static void configureOperatorOverrideButtonBindings(
      Robot rc, SmartHID operatorOverrideController) {

    operatorOverrideController.button(2).onTrue(Increment());

    operatorOverrideController
        .povUp()
        .onTrue(
            new InstantCommand(
                new Runnable() {
                  public void run() {
                    logf("Hit Axis 0");
                  }
                }));
  }

  public static Command Increment() {
    return new InstantCommand(
        new Runnable() {
          public void run() {
            logf("Increment");
          }
        });
  }
  ;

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
