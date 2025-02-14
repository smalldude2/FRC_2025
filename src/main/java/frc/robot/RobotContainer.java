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

import static frc.robot.subsystems.vision.VisionConstants.camera0Name;
import static frc.robot.subsystems.vision.VisionConstants.camera1Name;
import static frc.robot.subsystems.vision.VisionConstants.robotToCamera0;
import static frc.robot.subsystems.vision.VisionConstants.robotToCamera1;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.GyroIO.GyroIONoop;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO.ModuleIONoop;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOSpark;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO.ElevatorIONoop;
import frc.robot.subsystems.elevator.ElevatorIOFalcon;
import frc.robot.subsystems.intake.algae.AlgaeIntake;
import frc.robot.subsystems.intake.algae.AlgaeIntakeConstants;
import frc.robot.subsystems.intake.algae.AlgaeIntakeIO.AlgaeIntakeIONoop;
import frc.robot.subsystems.intake.algae.AlgaeIntakeIOFalcon;
import frc.robot.subsystems.intake.coral.CoralIntake;
import frc.robot.subsystems.intake.coral.CoralIntakeConstants;
import frc.robot.subsystems.intake.coral.CoralIntakeIO.CoralIntakeIONoop;
import frc.robot.subsystems.intake.coral.CoralIntakeIOFalcon;
import frc.robot.subsystems.intake.end_effector.EndEffector;
import frc.robot.subsystems.intake.end_effector.EndEffectorIO.EndEffectorIONoop;
import frc.robot.subsystems.intake.end_effector.EndEffectorIOFalcon;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO.VisionIONoop;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.util.SubsystemDM;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    // Subsystems
    private Drive drive;
    private Vision vision;
    private Elevator elevator;
    private AlgaeIntake algaeIntake;
    private CoralIntake coralIntake;
    private EndEffector endEffector;

    private SwerveDriveSimulation driveSimulation = null;

    // Controller
    private final CommandXboxController controller = new CommandXboxController(0);

    // Dashboard inputs
    private final LoggedDashboardChooser<Command> autoChooser;

    /**
     * The container for the robot. Contains subsystems, OI devices, and commands.
     */
    RobotContainer() {
        // Initialize the subsystems depending on our current mode
        switch (Constants.currentMode) {
            case REAL -> setupRealRobot();
            case SIM -> setupSimulatedRobot();
            case REPLAY -> setupReplayRobot();
        }

        // Set up auto routines
        autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

        // Set up development auto routines (mainly sysid)
        if (Constants.isDevelopmentBuild) {
            for (SubsystemDM system : SubsystemDM.ALL_SUBSYSTEMS) {
                system.exportDevelopmentAutonomous(autoChooser);
            }
        }

        // Configure the button bindings
        configureButtonBindings();
    }

    /**
     * This constructs the subsystems for a real robot Creates the subsystems with
     * the real hardware
     * IO implementations
     */
    void setupRealRobot() {
        // Drivetrain Subsystem
        drive = new Drive(
                new GyroIOPigeon2(),
                // new GyroIONavX(),
                new ModuleIOSpark(0),
                new ModuleIOSpark(1),
                new ModuleIOSpark(2),
                new ModuleIOSpark(3),
                (pose) -> {
                });

        // Vision Subsystem
        vision = new Vision(
                drive::addVisionMeasurement, new VisionIOLimelight(camera0Name, drive::getRotation)
        // new VisionIOLimelight(camera1Name, drive::getRotation)
        );

        // Elevator Subsystem
        elevator = new Elevator(new ElevatorIOFalcon());

        // Algae Subsystem
        algaeIntake = new AlgaeIntake(
                new AlgaeIntakeIOFalcon(AlgaeIntakeConstants.Position.Top),
                new AlgaeIntakeIOFalcon(AlgaeIntakeConstants.Position.Bottom));

        // Coral Subsystem
        coralIntake = new CoralIntake(
                new CoralIntakeIOFalcon(CoralIntakeConstants.Position.Right),
                new CoralIntakeIOFalcon(CoralIntakeConstants.Position.Left));

        // End Effector Subsystem
        endEffector = new EndEffector(new EndEffectorIOFalcon());
    }

    /**
     * This constructs the subsystems for a simulated robot Creates the subsystems
     * with the physics
     * sim IO implementations
     */
    void setupSimulatedRobot() {
        // Setup maple-sim swerve simulation
        driveSimulation = new SwerveDriveSimulation(
                DriveConstants.mapleSimConfig, new Pose2d(3, 3, new Rotation2d()));
        SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);

        // Drivetrain Subsystem using maple-sim
        drive = new Drive(
                new GyroIOSim(driveSimulation.getGyroSimulation()),
                new ModuleIOSim(driveSimulation.getModules()[0]),
                new ModuleIOSim(driveSimulation.getModules()[1]),
                new ModuleIOSim(driveSimulation.getModules()[2]),
                new ModuleIOSim(driveSimulation.getModules()[3]),
                driveSimulation::setSimulationWorldPose);

        // Vision Subsystem, maple-sim hooks into the photon vision sim infrastructure
        vision = new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVisionSim(
                        camera0Name, robotToCamera0, driveSimulation::getSimulatedDriveTrainPose),
                new VisionIOPhotonVisionSim(
                        camera1Name, robotToCamera1, driveSimulation::getSimulatedDriveTrainPose));

        // Elevator Subsystem Simulation (not implemented yet)
        elevator = new Elevator(new ElevatorIONoop());
        // elevator = new Elevator(new ElevatorIOSim());

        // Algae Subsystem Simulation (not implemented yet)
        algaeIntake = new AlgaeIntake(new AlgaeIntakeIONoop(), new AlgaeIntakeIONoop());
        // algaeIntake = new AlgaeIntake(new AlgaeIntakeIOSim(), new
        // AlgaeIntakeIOSim());

        // Coral Subsystem Simulation (not implemented yet)
        coralIntake = new CoralIntake(new CoralIntakeIONoop(), new CoralIntakeIONoop());
        // coralIntake = new CoralIntake(new CoralIntakeIOSim(), new
        // CoralIntakeIOSim());

        // End Effector Subsystem Simulation (not implemented yet)
        endEffector = new EndEffector(new EndEffectorIONoop());
        // endEffector = new EndEffector(new EndEffectorIOSim());
    }

    /**
     * This constructs the subsystems for a log replay robot Creates the subsystems
     * with the noop IO
     * implementations
     */
    void setupReplayRobot() {
        // Drivetrain Subsystem
        drive = new Drive(
                new GyroIONoop(),
                new ModuleIONoop(),
                new ModuleIONoop(),
                new ModuleIONoop(),
                new ModuleIONoop(),
                (pose) -> {
                });

        // Vision Subsystem
        vision = new Vision(drive::addVisionMeasurement, new VisionIONoop(), new VisionIONoop());

        // Elevator Subsystem
        elevator = new Elevator(new ElevatorIONoop());

        // Algae Subsystem
        algaeIntake = new AlgaeIntake(new AlgaeIntakeIONoop(), new AlgaeIntakeIONoop());

        // Coral Subsystem
        coralIntake = new CoralIntake(new CoralIntakeIONoop(), new CoralIntakeIONoop());

        // End Effector Subsystem
        endEffector = new EndEffector(new EndEffectorIONoop());
    }

    /**
     * Use this method to define your button->command mappings. Buttons can be
     * created by
     * instantiating a {@link GenericHID} or one of its subclasses ({@link
     * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing
     * it to a {@link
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
                                () -> drive.setPose(
                                        new Pose2d(drive.getPose().getTranslation(), new Rotation2d())),
                                drive)
                                .ignoringDisable(true));

        controller
                .povUp()
                .onTrue(
                        Commands.runOnce(
                                () -> elevator.setHeightMeters(elevator.getHeightMeters() + 0.1), elevator));
        controller
                .povDown()
                .onTrue(
                        Commands.runOnce(
                                () -> elevator.setHeightMeters(elevator.getHeightMeters() - 0.1), elevator));
        controller
                .povLeft()
                .onTrue(
                        Commands.runOnce(
                                () -> endEffector.setAngle(endEffector.getAngle().plus(Units.Radians.of(0.1))),
                                endEffector));
        controller
                .povRight()
                .onTrue(
                        Commands.runOnce(
                                () -> endEffector.setAngle(endEffector.getAngle().minus(Units.Radians.of(0.1))),
                                endEffector));

        controller.leftBumper().whileTrue(algaeIntake.intakeCommand());
        controller.rightBumper().whileTrue(algaeIntake.ejectCommand());
        controller.leftTrigger().whileTrue(coralIntake.intakeCommand());
        controller.rightTrigger().whileTrue(coralIntake.ejectCommand());
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    Command getAutonomousCommand() {
        return autoChooser.get();
    }

    /** Exports state from maple-sim to the telemetry */
    void updateSimulation() {
        if (Constants.currentMode != Constants.Mode.SIM)
            return;

        SimulatedArena.getInstance().simulationPeriodic();
        Logger.recordOutput(
                "FieldSimulation/RobotPosition", driveSimulation.getSimulatedDriveTrainPose());
        Logger.recordOutput(
                "FieldSimulation/Coral", SimulatedArena.getInstance().getGamePiecesArrayByType("Coral"));
        Logger.recordOutput(
                "FieldSimulation/Algae", SimulatedArena.getInstance().getGamePiecesArrayByType("Algae"));
    }
}
