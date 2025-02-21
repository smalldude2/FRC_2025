package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.commands.DriveCommands;
import frc.robot.util.hid.SmartHID;
import frc.robot.util.hid.SmartHIDXbox;

public class UserInput {
    /**
     * Use this method to define your button->command mappings. Buttons can be
     * created by
     * instantiating a {@link GenericHID} or one of its subclasses ({@link
     * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing
     * it to a {@link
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

        // Lock to 0deg when A button is held
        driveController
                .a()
                .whileTrue(
                        DriveCommands.joystickDriveAtAngle(
                                rc.drive,
                                () -> -driveController.getLeftY(),
                                () -> -driveController.getLeftX(),
                                () -> new Rotation2d()));

        driveController
                .y()
                .whileTrue(
                        DriveCommands.joystickDrive(
                                rc.drive,
                                () -> -driveController.getLeftY(),
                                () -> 0.0,
                                () -> -driveController.getRightX()));

        // Switch to X pattern when X button is pressed
        driveController.x().onTrue(Commands.runOnce(rc.drive::stopWithX, rc.drive));

        // Reset gyro to 0deg when B button is pressed
        driveController
                .b()
                .onTrue(
                        Commands.runOnce(
                                () -> rc.drive.setPose(
                                        new Pose2d(rc.drive.getPose().getTranslation(), new Rotation2d())),
                                rc.drive)
                                .ignoringDisable(true));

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

        driveController.leftBumper().whileTrue(rc.algaeIntake.intakeCommand());
        driveController.rightBumper().whileTrue(rc.algaeIntake.ejectCommand());
        driveController.leftTrigger().whileTrue(rc.coralIntake.intakeCommand());
        driveController.rightTrigger().whileTrue(rc.coralIntake.ejectCommand());
    }

    public static void configureOperatorButtonBindings(
            RobotContainer rc, SmartHID operatorController) {

        operatorController
                .button(9)
                .whileTrue(rc.elevator.goToCommand(Meters.of(1.08)));
        operatorController
                .button(8)
                .whileTrue(rc.elevator.goToCommand(Meters.of(.446)));
        operatorController
                .button(7)
                .whileTrue(rc.elevator.goToCommand(Meters.of(.095)));
        operatorController
                .button(6)
                .whileTrue(rc.elevator.goToCommand(Meters.of(.0)));

        // operatorController.button(4).whileTrue(PathfindingCommands.driveToNearestCoralRight(rc.drive));
        // operatorController.button(5).whileTrue(PathfindingCommands.driveToNearestCoralLeft(rc.drive));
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
                        Commands.runOnce(
                                () -> rc.elevator.setHeight(rc.elevator.getHeight().plus(Meters.of(0.1))),
                                rc.elevator));
        operatorOverrideController
                .button(10)
                .whileTrue(
                        Commands.runOnce(
                                () -> rc.elevator.setHeight(rc.elevator.getHeight().minus(Meters.of(0.1))),
                                rc.elevator));

        operatorOverrideController
                .button(6)
                .whileTrue(
                        Commands.runOnce(
                                () -> rc.elevator.setHeight(rc.elevator.getHeight().plus(Meters.of(0.01))),
                                rc.elevator));
        operatorOverrideController
                .button(5)
                .whileTrue(
                        Commands.runOnce(
                                () -> rc.elevator.setHeight(rc.elevator.getHeight().minus(Meters.of(0.01))),
                                rc.elevator));

        operatorOverrideController
                .button(12)
                .whileTrue(
                        Commands.runOnce(
                                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().plus(Degrees.of(5))),
                                rc.endEffector));
        operatorOverrideController
                .button(11)
                .whileTrue(
                        Commands.runOnce(
                                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().minus(Degrees.of(5))),
                                rc.endEffector));
    }
}
