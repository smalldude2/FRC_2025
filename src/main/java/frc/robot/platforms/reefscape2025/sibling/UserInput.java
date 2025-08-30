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
        .whileTrue(SiblingReefscapeCommands.CommandUtility.extendClimber(rc.siblingClimber, .25));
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
    operatorController
        .button(10)
        .whileTrue(
            rc.siblingClimber
                .SetUnLock()
                .andThen(new WaitCommand(0.1))
                .andThen(SiblingReefscapeCommands.CommandUtility.isClimberSafe(rc.siblingClimber)));
    operatorController
        .button(11)
        .whileTrue(
            SiblingReefscapeCommands.CommandUtility.scoreAdjustmentCommand(
                rc.endEffectorArm, rc.siblingElevator, rc.siblingClimber, rc.groundIntake));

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
  }

  public static void configureOperatorOverrideButtonBindings(
      Robot rc, SmartHID operatorOverrideController) {

    operatorOverrideController.button(2).onTrue(Increment());
    operatorOverrideController
        .button(8)
        .whileTrue(SiblingReefscapeCommands.Coral.ejectCoralCommand(rc.indexer, rc.groundIntake));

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
