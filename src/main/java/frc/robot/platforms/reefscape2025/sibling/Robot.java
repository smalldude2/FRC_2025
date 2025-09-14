package frc.robot.platforms.reefscape2025.sibling;

import static frc.robot.subsystems.vision.VisionConstants.camera0Name;
import static frc.robot.subsystems.vision.VisionConstants.camera1Name;
import static frc.robot.subsystems.vision.VisionConstants.robotToCamera0;
import static frc.robot.subsystems.vision.VisionConstants.robotToCamera1;
import static frc.robot.util.Log.logf;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.BuildConstants;
import frc.robot.Constants;
import frc.robot.platforms.reefscape2025.sibling.commands.AlgaeCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.ConstraintCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.CoralCommands;
import frc.robot.platforms.reefscape2025.sibling.commands.PathfindingCommands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.GyroIO.GyroIONoop;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO.ModuleIONoop;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.drive.TalonFXConstants;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.endEffector.intake.EndEffectorIntake;
import frc.robot.subsystems.groundIntake.GroundIntake;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.siblingClimber.SiblingClimber;
import frc.robot.subsystems.siblingElevator.SiblingElevator;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.util.Elastic;
import frc.robot.util.MotorTest;
import frc.robot.util.hid.SmartHID;
import frc.robot.util.hid.SmartHIDXbox;
import java.util.Set;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggedPowerDistribution;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.littletonrobotics.urcl.URCL;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class Robot extends LoggedRobot {
  // Simulation
  private SwerveDriveSimulation driveSimulation = null;

  // Test mode
  private MotorTest motorTest;

  private Command autonomousCommand;
  public static int count = 0;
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
  private final SendableChooser<Command> autoChooser;

  // Subsystems
  public Drive drive;
  public Vision vision;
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
    setupNamedCommands();

    // Set up auto routines
    autoChooser = AutoBuilder.buildAutoChooser();
    // Constants.loadPathPlannerPaths
    //  ? AutoBuilder.buildAutoChooser()
    //   : new SendableChooser<>());
    // if (!Constants.loadPathPlannerPaths) {
    // autoChooser.addDefaultOption(
    //     "testCase",
    //     ConstraintCommands.scoreAdjustmentCommand(
    //         endEffectorArm, siblingElevator, siblingClimber, groundIntake));
    // }

    autoChooser.addOption(
        "testCase",
        ConstraintCommands.scoreAdjustmentCommand(
            endEffectorArm, siblingElevator, siblingClimber, groundIntake));

    logf("auto options: %s", autoChooser.toString());

    // Set up development auto routines (mainly sysid)
    // if (Constants.isDevelopmentBuild) {
    //   for (SubsystemDM system : SubsystemDM.ALL_SUBSYSTEMS) {
    //     system.exportDevelopmentAutonomous(autoChooser);
    //   }
    // }

    // Configure the button bindings
    UserInput.configureDriverButtonBindings(this, driveController);
    UserInput.configureOperatorButtonBindings(this, operatorController);
    UserInput.configureOperatorOverrideButtonBindings(this, operatorOverrideController);

    PathfindingCommands.addPathsToTelemetry();

    // Helper for debugging motors in test mode
    motorTest = new MotorTest(driveController);

    SmartDashboard.putData(autoChooser);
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
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // return ConstraintCommands.scoreAdjustmentCommand(
    //     endEffectorArm, siblingElevator, siblingClimber, groundIntake);
    return autoChooser.getSelected();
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

  @Override
  public void robotPeriodic() {
    count++;
    // Switch thread to high priority to improve loop timing
    Threads.setCurrentThreadPriority(true, 99);

    // Runs the Scheduler. This is responsible for polling buttons, adding
    // newly-scheduled commands, running already-scheduled commands, removing
    // finished or interrupted commands, and running subsystem periodic() methods.
    // This must be called from the robot's periodic block in order for anything in
    // the Command-fbased framework to work.
    CommandScheduler.getInstance().run();

    // Return to normal thread priority
    Threads.setCurrentThreadPriority(false, 10);
  }

  @Override
  public void autonomousInit() {
    // Cancels all running commands at the start of teleop mode.
    var scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.setActiveButtonLoop(new EventLoop());

    autonomousCommand = getAutonomousCommand();
    logf("Auto %s", autonomousCommand.toString());
    logf("auto selected: %s", autoChooser.getSelected().toString());

    // schedule the autonomous command (example)
    if (autonomousCommand != null) {
      autonomousCommand.schedule();
    }

    Elastic.selectTab("Autonomous");
  }

  @Override
  public void teleopInit() {
    // Cancels all running commands at the start of teleop mode.
    var scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.setActiveButtonLoop(scheduler.getDefaultButtonLoop());

    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    // if (autonomousCommand != null) {
    // autonomousCommand.cancel();
    // }

    Elastic.selectTab("Teleoperated");

    // Run homing sequence
    // robotContainer.scheduleHomingSequence();
  }

  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    var scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.setActiveButtonLoop(new EventLoop());

    // robotContainer.getMotorTester().testInit();

    Elastic.selectTab("Test");
  }

  @Override
  public void testPeriodic() {
    // robotContainer.getMotorTester().testPeriodic();
  }

  @Override
  public void testExit() {
    // robotContainer.getMotorTester().testExit();
  }

  @Override
  public void simulationPeriodic() {
    // robotContainer.updateSimulation();
  }

  private void setupRobotLogging() {
    // Set up data receivers & replay source
    switch (currentRobotMode()) {
      case REAL:
        // Running on a real robot, log to a USB stick ("/U/logs")
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case SIM:
        // Running a physics simulator, log to NT
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        // Replaying a log, set up replay source
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    // Initialize URCL
    Logger.registerURCL(URCL.startExternal());

    // Initialize logging data from PDP
    LoggedPowerDistribution.getInstance(Constants.powerDistributionCanId, ModuleType.kRev);

    // Start AdvantageKit logger
    Logger.start();
  }

  private frc.robot.Constants.Mode currentRobotMode() {
    return Constants.currentMode;
  }

  private void logBuildInfo() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    switch (BuildConstants.DIRTY) {
      case 0:
        Logger.recordMetadata("GitDirty", "All changes committed");
        break;
      case 1:
        Logger.recordMetadata("GitDirty", "Uncommitted changes");
        break;
      default:
        Logger.recordMetadata("GitDirty", "Unknown");
        break;
    }
  }

  public double getEpochSeconds() {
    return Timer.getFPGATimestamp();
  }

  @Deprecated
  public int getRuntimeCount() {
    return (int) (getEpochSeconds() / getPeriod());
  }
}
