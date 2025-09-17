package frc.robot.platforms.reefscape2025.sibling;

import static frc.robot.util.Log.logf;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.platforms.reefscape2025.sibling.commands.AlgaeCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.ConstraintCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.CoralCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.DriveCommands;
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
    driveController.a().whileTrue(rc.indexer.IndexCommand());
    driveController.b().whileTrue(rc.endEffectorIntake.ReverseCommandCoral());
    driveController.y().whileTrue(CoralCommands.ejectIntake(rc.indexer, rc.groundIntake));
  }

  public static void configureOperatorButtonBindings(Robot rc, SmartHID operatorController) {

    // Ground Intake Commands
    operatorController.button(1).whileTrue(rc.groundIntake.HomeIntakeCommand());
    operatorController.button(2).whileTrue(rc.groundIntake.ExtendIntakeCommand());

    operatorController
        .button(3)
        .whileTrue(
            rc.groundIntake
                .ExtendIntakeCommand()
                .unless(() -> (rc.groundIntake.isGroundIntakeExtended()))
                .andThen(
                    CoralCommands.intakeCoral(
                        rc.indexer,
                        rc.groundIntake,
                        rc.siblingElevator,
                        rc.endEffectorArm,
                        rc.endEffectorIntake)));
    // Elevator Commands
    operatorController.button(4).whileTrue(rc.siblingElevator.MoveToPositionCommand(0));
    // operatorController.button(5).whileTrue(CoralCommands.driveToCoralL4(rc.drive));
    // Drive Coral Commands
    operatorController.button(5).whileTrue(CoralCommands.setCoralLeft());
    operatorController.button(6).whileTrue(CoralCommands.setCoralRight());

    operatorController
        .button(10)
        .whileTrue(
            CoralCommands.scoreCoralL1(
                rc.drive,
                rc.siblingElevator,
                rc.endEffectorArm,
                rc.endEffectorIntake,
                rc.siblingClimber,
                rc.groundIntake));

    operatorController
        .button(9)
        .whileTrue(
            CoralCommands.scoreCoralL2(
                rc.drive,
                rc.siblingElevator,
                rc.endEffectorArm,
                rc.endEffectorIntake,
                rc.siblingClimber,
                rc.groundIntake));

    operatorController
        .button(8)
        .whileTrue(
            CoralCommands.scoreCoralL3(
                rc.drive,
                rc.siblingElevator,
                rc.endEffectorArm,
                rc.endEffectorIntake,
                rc.siblingClimber,
                rc.groundIntake));

    operatorController
        .button(7)
        .whileTrue(
            CoralCommands.scoreCoralL4(
                rc.drive,
                rc.siblingElevator,
                rc.endEffectorArm,
                rc.endEffectorIntake,
                rc.siblingClimber,
                rc.groundIntake));

    // operatorController
    // .button(10)
    // .whileTrue(
    // AlgaeCommands.collectAlgae( // Collect algae L2
    // rc.siblingElevator,
    // rc.endEffectorArm,
    // rc.endEffectorIntake,
    // rc.drive,
    // rc.siblingClimber,
    // rc.groundIntake,
    // 290,
    // 8));

    operatorController.button(11).whileTrue(rc.groundIntake.ejectCoralCommand());

    // operatorController
    // .button(10)
    // .whileTrue(
    // AlgaeCommands.collectAlgae( // Collect algae L3
    // rc.siblingElevator,
    // rc.endEffectorArm,
    // rc.endEffectorIntake,
    // rc.drive,
    // rc.siblingClimber,
    // rc.groundIntake,
    // 290,
    // 10));

    operatorController
        .button(12)
        .whileTrue(
            AlgaeCommands.scoreBarge(
                rc.siblingElevator,
                rc.endEffectorArm,
                rc.endEffectorIntake,
                rc.drive,
                rc.siblingClimber,
                rc.groundIntake));

    // operatorController.button(15).whileTrue(rc.endEffectorArm.MoveToPositionCommand(0));
    operatorController
        .button(16)
        .whileTrue(
            ConstraintCommands.scoreAdjustmentCommand(
                    rc.endEffectorArm, rc.siblingElevator, rc.siblingClimber, rc.groundIntake)
                .andThen(rc.endEffectorArm.MoveToPositionCommand(0)));
    // operatorController
    // .button(5)
    // .whileTrue(
    // CoralCommands.positionCoralL3(
    // rc.siblingElevator, rc.endEffectorArm, rc.siblingClimber, rc.groundIntake));
    // operatorController
    // .button(6)
    // .whileTrue(
    // CoralCommands.positionCoralL4(
    // rc.siblingElevator, rc.endEffectorArm, rc.siblingClimber, rc.groundIntake));

    // operatorController.button(7).whileTrue(CoralCommands.driveToCoralL3(rc.drive,
    // false));
    // operatorController.button(8).whileTrue(CoralCommands.driveToCoralL4(rc.drive,
    // false));

    // operatorController
    // .button(9)
    // .whileTrue(
    // CoralCommands.rotateShoulderReverse(
    // rc.endEffectorArm, 0, rc.groundIntake, rc.siblingClimber,
    // rc.siblingElevator));

    // operatorController
    // .button(10)
    // .whileTrue(
    // CoralCommands.rotateShoulderReverse(
    // rc.endEffectorArm, 300, rc.groundIntake, rc.siblingClimber,
    // rc.siblingElevator));
    // operatorController
    // .button(11)
    // .whileTrue(
    // CoralCommands.rotateShoulderReverse(
    // rc.endEffectorArm, 330, rc.groundIntake, rc.siblingClimber,
    // rc.siblingElevator));
    // TODO need to fix on push

    // operatorController
    // .axisLessThan(1, -.8)
    // .whileTrue(CoralCommands.IntakeCoralEndEffector(rc.endEffectorIntake));

    // operatorController
    // .axisGreaterThan(1, .8)
    // .whileTrue(CoralCommands.ScoreCoralCommand(rc.endEffectorIntake));

    // operatorController
    // .axisGreaterThan(0, .8)
    // .whileTrue(CoralCommands.driveToCoralL3(rc.drive, true));

    // operatorController.axisLessThan(0,
    // -.8).whileTrue(CoralCommands.driveToCoralL4(rc.drive,
    // true));
  }

  public static void configureOperatorOverrideButtonBindings(
      Robot rc, SmartHID operatorOverrideController) {
    operatorOverrideController.button(1).onTrue(rc.siblingElevator.MoveToPositionCommand(0));
    operatorOverrideController.button(2).onTrue(rc.siblingElevator.MoveToPositionCommand(5));
    operatorOverrideController.button(3).onTrue(rc.siblingElevator.MoveToPositionCommand(10));
    operatorOverrideController.button(4).onTrue(rc.siblingElevator.MoveToPositionCommand(15));

    operatorOverrideController.button(5).onTrue(rc.siblingClimber.Retract(-0.05));
    operatorOverrideController.button(6).onTrue(rc.siblingClimber.Extend(0.25));
    operatorOverrideController.button(7).onTrue(rc.siblingClimber.ActivateIntake());
    operatorOverrideController.button(8).onTrue(rc.siblingElevator.HomingCommand());

    operatorOverrideController
        .button(9)
        .whileTrue(
            ConstraintCommands.scoreAdjustmentCommand(
                    rc.endEffectorArm, rc.siblingElevator, rc.siblingClimber, rc.groundIntake)
                .andThen(rc.endEffectorArm.MoveToPositionCommand(0)));
    // operatorOverrideController
    // .button(10)
    // .whileTrue(
    // CoralCommands.positionCoralL4(
    // rc.siblingElevator, rc.endEffectorArm, rc.siblingClimber, rc.groundIntake));

    operatorOverrideController.povUp().whileTrue(rc.siblingElevator.MoveUp(1));
    operatorOverrideController.povRight().whileTrue(rc.siblingElevator.MoveDown(1));
    operatorOverrideController.povDown().whileTrue(rc.endEffectorArm.MoveClockwise(5));
    operatorOverrideController.povLeft().whileTrue(rc.endEffectorArm.MoveCounterClockwise(5));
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
}
