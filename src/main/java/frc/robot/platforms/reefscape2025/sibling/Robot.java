package frc.robot.platforms.reefscape2025.sibling;

import static edu.wpi.first.units.Units.Meters;
import static frc.robot.subsystems.vision.VisionConstants.camera0Name;
import static frc.robot.subsystems.vision.VisionConstants.camera1Name;
import static frc.robot.subsystems.vision.VisionConstants.robotToCamera0;
import static frc.robot.subsystems.vision.VisionConstants.robotToCamera1;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.DistanceUnit;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.platforms.PlatformBase;
import frc.robot.platforms.reefscape2025.sibling.commands.AlgaeCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.CoralCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.PathfindingCommands;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIO.ClimberIONoop;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.GyroIO.GyroIONoop;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO.ModuleIONoop;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.drive.TalonFXConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO.ElevatorIONoop;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.endEffector.intake.EndEffectorIntake;
import frc.robot.subsystems.groundIntake.GroundIntake;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.algae.AlgaeIntake;
import frc.robot.subsystems.intake.algae.AlgaeIntakeIO.AlgaeIntakeIONoop;
import frc.robot.subsystems.intake.coral.CoralIntake;
import frc.robot.subsystems.intake.coral.CoralIntakeIO.CoralIntakeIONoop;
import frc.robot.subsystems.intake.coral.CoralPresenceSensorIO.CoralPresenceSensorIONoop;
import frc.robot.subsystems.intake.end_effector.EndEffector;
import frc.robot.subsystems.intake.end_effector.EndEffectorConstants;
import frc.robot.subsystems.intake.end_effector.EndEffectorIO.EndEffectorIONoop;
import frc.robot.subsystems.intake.end_effector.EndEffectorIOSim;
import frc.robot.subsystems.siblingClimber.SiblingClimber;
import frc.robot.subsystems.siblingElevator.SiblingElevator;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO.VisionIONoop;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.util.MotorTest;
import frc.robot.util.SubsystemDM;
import frc.robot.util.assembly.Range;
import frc.robot.util.assembly.Zone;
import frc.robot.util.hid.SmartHID;
import frc.robot.util.hid.SmartHIDXbox;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class Robot extends PlatformBase {
  // Simulation
  private SwerveDriveSimulation driveSimulation = null;

  // Test mode
  private MotorTest motorTest;

  // Controllers
  private final SmartHIDXbox driveController =
      new SmartHIDXbox(
          "Drive Controller",
          Set.of(
              "Logitech Gamepad F310",
              "Microsoft Xbox Series SX Controller",
              "Controller Xbox One For Windows"));
  private final SmartHID operatorController =
      new SmartHID("Operator Controller", Set.of("Generic USB Joystick"));
  private final SmartHID operatorOverrideController =
      new SmartHID("Operator Override Controller", Set.of("Controller (ZERO-Pi Fighting Board)"));

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  // Subsystems
  public Drive drive;
  public Vision vision;
  public Elevator elevator;
  public AlgaeIntake algaeIntake;
  public CoralIntake coralIntake;
  public EndEffector endEffector;
  public Climber climber;
  public GroundIntake groundIntake;
  public Indexer indexer;
  public SiblingElevator siblingElevator;
  public EndEffectorIntake endEffectorIntake;
  public EndEffectorArm endEffectorArm;
  public SiblingClimber siblingClimber;

  public Robot() {
    // Initialize the subsystems depending on our current mode
    switch (Constants.currentMode) {
      case REAL -> setupRealRobot();
      case SIM -> setupSimulatedRobot();
      case REPLAY -> setupReplayRobot();
    }

    buildAssemblies();

    // Set up auto routines
    autoChooser =
        new LoggedDashboardChooser<>(
            "Auto Choices",
            Constants.loadPathPlannerPaths
                ? AutoBuilder.buildAutoChooser()
                : new SendableChooser<>());
    if (!Constants.loadPathPlannerPaths) {
      autoChooser.addDefaultOption("None", Commands.none());
    }

    // Set up development auto routines (mainly sysid)
    if (Constants.isDevelopmentBuild) {
      for (SubsystemDM system : SubsystemDM.ALL_SUBSYSTEMS) {
        system.exportDevelopmentAutonomous(autoChooser);
      }
    }

    // Configure the button bindings
    UserInput.configureDriverButtonBindings(this, driveController);
    UserInput.configureOperatorButtonBindings(this, operatorController);
    UserInput.configureOperatorOverrideButtonBindings(this, operatorOverrideController);

    PathfindingCommands.addPathsToTelemetry();

    // Helper for debugging motors in test mode
    motorTest = new MotorTest(driveController);

    setupNamedCommands();
  }

  private void buildAssemblies() {
    List<Zone<AngleUnit, DistanceUnit>> algaeExclusionZones =
        List.of(
            Zone.of(
                Meters.of(0.5),
                Range.of(
                    EndEffectorConstants.bottomLimit, EndEffectorConstants.topLimitCollision)));
    List<Zone<AngleUnit, DistanceUnit>> normalExclusionZones =
        List.of(
            Zone.of(
                Meters.of(0.0),
                Range.of(EndEffectorConstants.bottomLimit, EndEffectorConstants.topLimit)),
            Zone.of(
                Meters.of(0.02),
                Range.of(EndEffectorConstants.bottomLimit, EndEffectorConstants.topLimit)),
            Zone.of(
                Meters.of(0.1),
                Range.of(
                    EndEffectorConstants.bottomLimit, EndEffectorConstants.topLimitCollision)));

    BooleanSupplier isAlgae = () -> algaeIntake.hasAlgae();
    BooleanSupplier isNormal = () -> !algaeIntake.hasAlgae();

    endEffector
        .getAssembly()
        .withParent(elevator.getAssembly())
        .addExclusionZones(Zone.andConditionBulk(algaeExclusionZones, isAlgae))
        .addExclusionZones(Zone.andConditionBulk(normalExclusionZones, isNormal))
        .build();
  }

  /**
   * This constructs the subsystems for a real robot Creates the subsystems with the real hardware
   * IO implementations
   */
  private void setupRealRobot() {
    // Drivetrain Subsystem
    drive =
        new Drive(
            // new GyroIONavX(),
            new GyroIOPigeon2(),
            // This is a bad way to condition the gear ratio on the module type, but i didnt
            // want to edit the auto generated tuner constants file
            new ModuleIOTalonFX(0, TalonFXConstants.FrontLeft),
            new ModuleIOTalonFX(1, TalonFXConstants.FrontRight),
            new ModuleIOTalonFX(2, TalonFXConstants.BackLeft),
            new ModuleIOTalonFX(3, TalonFXConstants.BackRight),
            (pose) -> {});
    siblingElevator = new SiblingElevator(); // Initialize the sibling elevator subsystem
    endEffectorIntake = new EndEffectorIntake(); // Initialize the coral effector subsystem
    endEffectorArm =
        new EndEffectorArm(
            siblingElevator::getPositionInInches); // Initialize the coral effector tilt subsystem

    // Ground Intake Subsystem
    groundIntake = new GroundIntake();

    // Indexer Subsystem
    indexer = new Indexer();

    // Sibling climber subsystem
    siblingClimber = new SiblingClimber();

    // Vision Subsystem
    vision =
        new Vision(
            drive::addVisionMeasurement,
            new VisionIOLimelight(camera0Name, drive::getRotation),
            new VisionIOLimelight(camera1Name, drive::getRotation));

    // // Elevator Subsystem
    // elevator = new Elevator(new ElevatorIOTalonFX());

    // // Algae Subsystem
    // algaeIntake =
    // new AlgaeIntake(
    // new AlgaeIntakeIOTalonSRX(AlgaeIntakeConstants.Position.Top),
    // new AlgaeIntakeIOTalonSRX(AlgaeIntakeConstants.Position.Bottom));

    // // Coral Subsystem
    // coralIntake =
    // new CoralIntake(
    // new CoralPresenceSensorIOAnalogue(),
    // new CoralIntakeIOTalonSRX(CoralIntakeConstants.Position.Right),
    // new CoralIntakeIOTalonSRX(CoralIntakeConstants.Position.Left));

    // // End Effector Subsystem
    // endEffector = new EndEffector(new EndEffectorIOTalonFX());
    // // climber subsystem
    // climber = new Climber(new ClimberIOFalcon());

    // Vision Subsystem
    // vision = new Vision(drive::addVisionMeasurement, new VisionIONoop(), new
    // VisionIONoop());

    // Elevator Subsystem
    elevator = new Elevator(new ElevatorIONoop());

    // Algae Subsystem
    algaeIntake = new AlgaeIntake(new AlgaeIntakeIONoop(), new AlgaeIntakeIONoop());

    // Coral Subsystem
    coralIntake =
        new CoralIntake(
            new CoralPresenceSensorIONoop(), new CoralIntakeIONoop(), new CoralIntakeIONoop());

    // End Effector Subsystem
    endEffector = new EndEffector(new EndEffectorIONoop());
    climber = new Climber(new ClimberIONoop());
  }

  /**
   * This constructs the subsystems for a simulated robot Creates the subsystems with the physics
   * sim IO implementations
   */
  private void setupSimulatedRobot() {
    // Setup maple-sim swerve simulation
    driveSimulation =
        new SwerveDriveSimulation(
            DriveConstants.mapleSimConfig, new Pose2d(3, 3, new Rotation2d()));
    SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);
    SimulatedArena.getInstance().resetFieldForAuto();

    // Drivetrain Subsystem using maple-sim
    drive =
        new Drive(
            new GyroIOSim(driveSimulation.getGyroSimulation()),
            new ModuleIOSim(driveSimulation.getModules()[0]),
            new ModuleIOSim(driveSimulation.getModules()[1]),
            new ModuleIOSim(driveSimulation.getModules()[2]),
            new ModuleIOSim(driveSimulation.getModules()[3]),
            driveSimulation::setSimulationWorldPose);

    siblingElevator = new SiblingElevator(); // Initialize the sibling elevator subsystem
    endEffectorIntake = new EndEffectorIntake(); // Initialize the coral effector subsystem
    endEffectorArm =
        new EndEffectorArm(
            siblingElevator::getPositionInInches); // Initialize the coral effector tilt subsystem

    // Ground Intake Subsystem
    groundIntake = new GroundIntake();

    // Indexer Subsystem
    indexer = new Indexer();

    // Sibling climber subsystem
    siblingClimber = new SiblingClimber();

    // Vision Subsystem, maple-sim hooks into the photon vision sim infrastructure
    vision =
        new Vision(
            drive::addVisionMeasurement,
            new VisionIOPhotonVisionSim(
                camera0Name, robotToCamera0, driveSimulation::getSimulatedDriveTrainPose),
            new VisionIOPhotonVisionSim(
                camera1Name, robotToCamera1, driveSimulation::getSimulatedDriveTrainPose));

    // Elevator Subsystem Simulation (not implemented yet)
    elevator = new Elevator(new ElevatorIOSim());
    // elevator = new Elevator(new ElevatorIOSim());

    // Algae Subsystem Simulation (not implemented yet)
    algaeIntake = new AlgaeIntake(new AlgaeIntakeIONoop(), new AlgaeIntakeIONoop());
    // algaeIntake = new AlgaeIntake(new AlgaeIntakeIOSim(), new
    // AlgaeIntakeIOSim());

    // Coral Subsystem Simulation (not implemented yet)
    coralIntake =
        new CoralIntake(
            new CoralPresenceSensorIONoop(), new CoralIntakeIONoop(), new CoralIntakeIONoop());
    // coralIntake = new CoralIntake(new CoralIntakeIOSim(), new
    // CoralIntakeIOSim());

    // End Effector Subsystem Simulation (not implemented yet)
    endEffector = new EndEffector(new EndEffectorIOSim());
    // endEffector = new EndEffector(new EndEffectorIOSim());
    climber = new Climber(new ClimberIONoop());
  }

  /**
   * This constructs the subsystems for a log replay robot Creates the subsystems with the noop IO
   * implementations
   */
  private void setupReplayRobot() {
    // Drivetrain Subsystem
    drive =
        new Drive(
            new GyroIONoop(),
            new ModuleIONoop(),
            new ModuleIONoop(),
            new ModuleIONoop(),
            new ModuleIONoop(),
            (pose) -> {});

    // Vision Subsystem
    vision = new Vision(drive::addVisionMeasurement, new VisionIONoop(), new VisionIONoop());

    // Elevator Subsystem
    elevator = new Elevator(new ElevatorIONoop());

    // Algae Subsystem
    algaeIntake = new AlgaeIntake(new AlgaeIntakeIONoop(), new AlgaeIntakeIONoop());

    // Coral Subsystem
    coralIntake =
        new CoralIntake(
            new CoralPresenceSensorIONoop(), new CoralIntakeIONoop(), new CoralIntakeIONoop());

    // End Effector Subsystem
    endEffector = new EndEffector(new EndEffectorIONoop());
    climber = new Climber(new ClimberIONoop());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  /** Exports state from maple-sim to the telemetry */
  public void updateSimulation() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    SimulatedArena.getInstance().simulationPeriodic();
    Logger.recordOutput(
        "FieldSimulation/RobotPosition", driveSimulation.getSimulatedDriveTrainPose());
    Logger.recordOutput(
        "FieldSimulation/Coral", SimulatedArena.getInstance().getGamePiecesArrayByType("Coral"));
    Logger.recordOutput(
        "FieldSimulation/Algae", SimulatedArena.getInstance().getGamePiecesArrayByType("Algae"));

    Logger.recordOutput("FieldSimulation/Origin3d", Pose3d.kZero);
    Logger.recordOutput("FieldSimulation/Origin2d", Pose2d.kZero);
  }

  /** Test mode implementation */
  public MotorTest getMotorTester() {
    return motorTest;
  }

  public void scheduleHomingSequence() {
    siblingElevator.BeginHome();
    endEffectorIntake.stopMoving();
    endEffectorArm.markHomeCoralEffector();
  }

  private void setupNamedCommands() {
    NamedCommands.registerCommand(
        "CoralPositionL1",
        CoralCommands.positionCoralL1(
            siblingElevator, endEffectorArm, siblingClimber, groundIntake));
    NamedCommands.registerCommand(
        "CoralPositionL3",
        CoralCommands.positionCoralL3(
            siblingElevator, endEffectorArm, siblingClimber, groundIntake));
    NamedCommands.registerCommand(
        "CoralPositionL4",
        CoralCommands.positionCoralL4(
            siblingElevator, endEffectorArm, siblingClimber, groundIntake));
    NamedCommands.registerCommand(
        "CoralIntake",
        CoralCommands.intakeCoral(
            indexer, groundIntake, siblingElevator, endEffectorArm, endEffectorIntake));
    NamedCommands.registerCommand("CoralScore", CoralCommands.ScoreCoralCommand(endEffectorIntake));
    NamedCommands.registerCommand(
        "Collect Algae",
        AlgaeCommands.collectAlgae(
            siblingElevator,
            endEffectorArm,
            endEffectorIntake,
            drive,
            siblingClimber,
            groundIntake,
            285,
            8));
  }
}
