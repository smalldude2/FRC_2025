package frc.robot;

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
            () -> -driveController.getRightX()));

    // Lock to 0° when A button is held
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

    // Reset gyro to 0° when B button is pressed
    driveController
        .b()
        .onTrue(
            Commands.runOnce(
                    () ->
                        rc.drive.setPose(
                            new Pose2d(rc.drive.getPose().getTranslation(), new Rotation2d())),
                    rc.drive)
                .ignoringDisable(true));

    driveController
        .povUp()
        .onTrue(
            Commands.runOnce(
                () -> rc.elevator.setHeightMeters(rc.elevator.getHeightMeters() + 0.1),
                rc.elevator));
    driveController
        .povDown()
        .onTrue(
            Commands.runOnce(
                () -> rc.elevator.setHeightMeters(rc.elevator.getHeightMeters() - 0.1),
                rc.elevator));
    driveController
        .povLeft()
        .onTrue(
            Commands.runOnce(
                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().plus(Radians.of(0.1))),
                rc.endEffector));
    driveController
        .povRight()
        .onTrue(
            Commands.runOnce(
                () -> rc.endEffector.setAngle(rc.endEffector.getAngle().minus(Radians.of(0.1))),
                rc.endEffector));

    driveController.leftBumper().whileTrue(rc.algaeIntake.intakeCommand());
    driveController.rightBumper().whileTrue(rc.algaeIntake.ejectCommand());
    driveController.leftTrigger().whileTrue(rc.coralIntake.intakeCommand());
    driveController.rightTrigger().whileTrue(rc.coralIntake.ejectCommand());
  }

  public static void configureOperatorButtonBindings(
      RobotContainer rc, SmartHID operatorController) {}
}
