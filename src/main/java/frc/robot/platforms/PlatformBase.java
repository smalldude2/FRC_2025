package frc.robot.platforms;

import com.pathplanner.lib.commands.PathfindingCommand;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.BuildConstants;
import frc.robot.Constants;
import frc.robot.platforms.reefscape2025.sibling.Robot;
import frc.robot.util.Elastic;

import static frc.robot.util.Log.logf;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggedPowerDistribution;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.littletonrobotics.urcl.URCL;

public class PlatformBase extends LoggedRobot {
  public static int count = 0;
  public static boolean driveCoralLeft = false;
  private Robot robot;
  private Command autonomousCommand;

  public PlatformBase() {
    super();
    logBuildInfo();
    setupRobotLogging();

    CameraServer.startAutomaticCapture();

    // We handle our own joysticks warning
    DriverStation.silenceJoystickConnectionWarning(true);

    // Encourages the just in time (jit) compiler to compile the pathfinding algos
    PathfindingCommand.warmupCommand().schedule();

    // Expose deploy directory on a webserver
    // Used for elastic to download the correct layout from the robot
    WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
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
    // the Command-based framework to work.
    CommandScheduler.getInstance().run();

    // Return to normal thread priority
    Threads.setCurrentThreadPriority(false, 10);
  }

  @Override
  public void autonomousInit() {
    logf("********RUNNING AUTO*************", null);
    // Cancels all running commands at the start of teleop mode.
    var scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.setActiveButtonLoop(new EventLoop());

    autonomousCommand = robot.getAutonomousCommand();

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
