// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import static frc.robot.subsystems.vision.VisionConstants.*;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO.GyroIONoop;
import frc.robot.subsystems.drive.GyroIONavX;
import frc.robot.subsystems.drive.ModuleIO.ModuleIONoop;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOSpark;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO.ElevatorIONoop;
import frc.robot.subsystems.elevator.ElevatorIOFalcon;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.intake.algae.AlgaeIntake;
import frc.robot.subsystems.intake.algae.AlgaeIntakeConstants;
import frc.robot.subsystems.intake.algae.AlgaeIntakeIO.AlgaeIntakeIONoop;
import frc.robot.subsystems.intake.algae.AlgaeIntakeIOFalcon;
import frc.robot.subsystems.intake.algae.AlgaeIntakeIOSim;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO.VisionIONoop;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.util.SubsystemDM;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private Drive drive;
  private Vision vision;
  private Elevator elevator;
  private AlgaeIntake algaeIntake;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL -> setupRealRobot();
      case SIM -> setupSimulatedRobot();
      case REPLAY -> setupReplayRobot();
    }

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // Set up development auto routines
    if (Constants.isDevelopmentBuild) {
      for (SubsystemDM system : SubsystemDM.SUBSYSTEMS) {
        system.exportDevelopmentAutonomous(autoChooser);
      }
    }

    // Configure the button bindings
    configureButtonBindings();
  }

  void setupRealRobot() {
    // Real robot, instantiate hardware IO implementations
    drive =
        new Drive(
            // new GyroIOPigeon2(),
            new GyroIONavX(),
            new ModuleIOSpark(0),
            new ModuleIOSpark(1),
            new ModuleIOSpark(2),
            new ModuleIOSpark(3));
    vision =
        new Vision(
            drive::addVisionMeasurement,
            new VisionIOLimelight(camera0Name, drive::getRotation),
            new VisionIOLimelight(camera1Name, drive::getRotation));
    elevator = new Elevator(new ElevatorIOFalcon());
    algaeIntake =
        new AlgaeIntake(
            new AlgaeIntakeIOFalcon(AlgaeIntakeConstants.Position.Top),
            new AlgaeIntakeIOFalcon(AlgaeIntakeConstants.Position.Bottom));
  }

  void setupSimulatedRobot() {
    // Sim robot, instantiate physics sim IO implementations
    drive =
        new Drive(
            new GyroIONoop(),
            new ModuleIOSim(),
            new ModuleIOSim(),
            new ModuleIOSim(),
            new ModuleIOSim());
    vision =
        new Vision(
            drive::addVisionMeasurement,
            new VisionIOPhotonVisionSim(camera0Name, robotToCamera0, drive::getPose),
            new VisionIOPhotonVisionSim(camera1Name, robotToCamera1, drive::getPose));
    elevator = new Elevator(new ElevatorIOSim());
    algaeIntake = new AlgaeIntake(new AlgaeIntakeIOSim(), new AlgaeIntakeIOSim());
  }

  void setupReplayRobot() {
    // Replayed robot, disable IO implementations
    drive =
        new Drive(
            new GyroIONoop(),
            new ModuleIONoop(),
            new ModuleIONoop(),
            new ModuleIONoop(),
            new ModuleIONoop());
    vision = new Vision(drive::addVisionMeasurement, new VisionIONoop(), new VisionIONoop());
    elevator = new Elevator(new ElevatorIONoop());
    algaeIntake = new AlgaeIntake(new AlgaeIntakeIONoop(), new AlgaeIntakeIONoop());
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Lock to 0° when A button is held
    controller
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> new Rotation2d()));

    controller
        .y()
        .whileTrue(
            DriveCommands.joystickDrive(drive, () -> -controller.getLeftY(), () -> 0.0, () -> 0.0));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Reset gyro to 0° when B button is pressed
    controller
        .b()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), new Rotation2d())),
                    drive)
                .ignoringDisable(true));

    controller
        .povUp()
        .onTrue(
            Commands.runOnce(
                () -> elevator.setHeightMeters(elevator.getHeightMeters() + 1.0), elevator));
    controller
        .povDown()
        .onTrue(
            Commands.runOnce(
                () -> elevator.setHeightMeters(elevator.getHeightMeters() - 1.0), elevator));

    controller.leftBumper().whileTrue(algaeIntake.intakeCommand());
    controller.rightBumper().whileTrue(algaeIntake.ejectCommand());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
