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

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.drive.DriveConstants.angularSpeedLimitMultiplier;
import static frc.robot.subsystems.drive.DriveConstants.driveBaseRadius;
import static frc.robot.subsystems.drive.DriveConstants.maxSpeedMetersPerSec;
import static frc.robot.subsystems.drive.DriveConstants.maxSwerveRotationRate;
import static frc.robot.subsystems.drive.DriveConstants.moduleTranslations;
import static frc.robot.subsystems.drive.DriveConstants.odometryNoiseAngle;
import static frc.robot.subsystems.drive.DriveConstants.odometryNoiseTranslate;
import static frc.robot.subsystems.drive.DriveConstants.poseController;
import static frc.robot.subsystems.drive.DriveConstants.ppConfig;
import static frc.robot.subsystems.drive.DriveConstants.useSwerveSetpointGenerator;
import static frc.robot.subsystems.drive.DriveConstants.visionNoise;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.platforms.reefscape2025.sibling.commands.DriveCommands;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.util.ConnectionAlertHelper;
import frc.robot.util.LocalADStarAK;
import frc.robot.util.SubsystemDM;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.Consumer;
import java.util.stream.Collectors;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/** This subsystem implements the drive train */
public class Drive extends SubsystemDM {
  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;

  // Field for telemetry
  private final Field2d field2d = new Field2d();

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(moduleTranslations);
  private Rotation2d rawGyroRotation = new Rotation2d();
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };

  private final SwerveSetpointGenerator setpointGenerator;
  private SwerveSetpoint previousSetpoint;

  private SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(
          kinematics,
          rawGyroRotation,
          lastModulePositions,
          new Pose2d(),
          VecBuilder.fill(odometryNoiseTranslate, odometryNoiseTranslate, odometryNoiseAngle),
          VecBuilder.fill(visionNoise, visionNoise, visionNoise));

  private static List<Pose2d> APRIL_TAGS =
      VisionConstants.aprilTagLayout.getTags().stream()
          .map((tag) -> tag.pose.toPose2d())
          .collect(Collectors.toList());

  private final Consumer<Pose2d> resetSimulationPoseCallback;

  private Optional<Pose2d> lastTrajTarget = Optional.empty();

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO,
      Consumer<Pose2d> resetSimulationPoseCallBack) {
    this.gyroIO = gyroIO;
    this.resetSimulationPoseCallback = resetSimulationPoseCallBack;

    // Create each module
    modules[0] = new Module(flModuleIO, 0);
    modules[1] = new Module(frModuleIO, 1);
    modules[2] = new Module(blModuleIO, 2);
    modules[3] = new Module(brModuleIO, 3);

    // Registers the sholder motor for open loop testing
    registerTestableModule("Swerve Front Left", flModuleIO, Volts.of(-4.0), Volts.of(4.0));
    registerTestableModule("Swerve Front Right", frModuleIO, Volts.of(-4.0), Volts.of(4.0));
    registerTestableModule("Swerve Back Left", blModuleIO, Volts.of(-4.0), Volts.of(4.0));
    registerTestableModule("Swerve Back Right", brModuleIO, Volts.of(-4.0), Volts.of(4.0));

    setpointGenerator = new SwerveSetpointGenerator(ppConfig, maxSwerveRotationRate);
    previousSetpoint =
        new SwerveSetpoint(
            getChassisSpeeds(), getModuleStates(), DriveFeedforwards.zeros(modules.length));

    // Usage reporting for swerve template
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);

    // Start odometry thread
    if (flModuleIO instanceof ModuleIOSpark) {
      SparkOdometryThread.getInstance().start();
    } else if (flModuleIO instanceof ModuleIOTalonFX) {
      PhoenixOdometryThread.getInstance().start();
    }

    setupPathPlanner();
    setupDashboard();

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Seconds.of(5),
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism((voltage) -> runCharacterization(voltage), null, this));
  }

  /** Configure AutoBuilder for PathPlanner */
  private void setupPathPlanner() {
    // Configure using pathplanner for autonomous
    AutoBuilder.configure(
        // Give pathplanner the method references necessary to drive the robot
        this::getPose,
        this::setPose,
        this::getChassisSpeeds,
        this::runVelocity,
        // PIDs for path following
        poseController,
        // Robot config defined on DriveConstants
        ppConfig,
        // Predicate indicating when path need to be mirrored
        () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
        // Reference to the subsystem pathing commands should require
        this);

    // Use a pathfinder that works correctly with advantage kit
    Pathfinding.setPathfinder(new LocalADStarAK());

    // Allows pathplanner to put the current trajectory on our telemetry
    PathPlannerLogging.setLogActivePathCallback(
        (activePath) -> {
          field2d.getObject("Trajectory").setPoses(activePath);
          Logger.recordOutput(
              "Odometry/Trajectory", activePath.toArray(new Pose2d[activePath.size()]));
        });

    // Allows pathplanner to put the current trajectory setpoint on our telemetry
    PathPlannerLogging.setLogTargetPoseCallback(
        (targetPose) -> {
          lastTrajTarget = Optional.of(targetPose);
          field2d.getObject("TrajectorySetpoint").setPose(targetPose);
          Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
        });
  }

  /** Put put telemetry on driver dash board */
  private void setupDashboard() {
    // Put the field/odomatry data on the dash board
    SmartDashboard.putData("Field", field2d);

    // Put the swerve drive info on the dash board
    SmartDashboard.putData(
        "Swerve Drive",
        new Sendable() {
          @Override
          public void initSendable(SendableBuilder builder) {
            builder.setSmartDashboardType("SwerveDrive");

            SwerveModuleState frontLeftModule = modules[0].getState();
            SwerveModuleState frontRightModule = modules[1].getState();
            SwerveModuleState backLeftModule = modules[2].getState();
            SwerveModuleState backRightModule = modules[3].getState();

            builder.addDoubleProperty(
                "Front Left Angle", () -> frontLeftModule.angle.getRadians(), null);
            builder.addDoubleProperty(
                "Front Left Velocity", () -> frontLeftModule.speedMetersPerSecond, null);

            builder.addDoubleProperty(
                "Front Right Angle", () -> frontRightModule.angle.getRadians(), null);
            builder.addDoubleProperty(
                "Front Right Velocity", () -> frontRightModule.speedMetersPerSecond, null);

            builder.addDoubleProperty(
                "Back Left Angle", () -> backLeftModule.angle.getRadians(), null);
            builder.addDoubleProperty(
                "Back Left Velocity", () -> backLeftModule.speedMetersPerSecond, null);

            builder.addDoubleProperty(
                "Back Right Angle", () -> backRightModule.angle.getRadians(), null);
            builder.addDoubleProperty(
                "Back Right Velocity", () -> backRightModule.speedMetersPerSecond, null);

            builder.addDoubleProperty("Robot Angle", () -> getRotation().getRadians(), null);
          }
        });
  }

  @Override
  public void periodic() {
    // Read inputs from each motor
    odometryLock.lock(); // Prevents odometry updates while reading data

    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    ConnectionAlertHelper.reportConnected("Gyro", gyroInputs.connected);

    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // Log empty setpoint states when disabled
    if (DriverStation.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
    }

    // Update odometry
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;

    // NOTE: mixing spark and phenonix devices is unsupported and will result in an
    // array index out
    // of bounds error here
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distanceMeters
                    - lastModulePositions[moduleIndex].distanceMeters,
                modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      // Log distance to nearest apriltag
      Pose2d nearestAprilTag = getPose().nearest(APRIL_TAGS);
      Distance distance =
          Meters.of(nearestAprilTag.getTranslation().getDistance(getPose().getTranslation()));
      Logger.recordOutput("Odometry/DistanceToAprilTag", distance);

      // Update gyro angle
      if (gyroInputs.connected) {
        // Time stamp queue for gyro isnt available on the first loop cycle
        if (gyroInputs.odometryYawPositions.length == 0) {
          break;
        }
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the kinematics and module deltas
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Apply update
      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }

    field2d.setRobotPose(getPose());
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisSpeeds speeds) {
    // Calculate module setpoints
    SwerveModuleState[] setpointStates;
    if (useSwerveSetpointGenerator) {
      previousSetpoint = setpointGenerator.generateSetpoint(previousSetpoint, speeds, 0.02);
      setpointStates = previousSetpoint.moduleStates();

      Logger.recordOutput("SwerveChassisSpeeds/Setpoints", previousSetpoint.robotRelativeSpeeds());
    } else {
      ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
      setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
      SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, maxSpeedMetersPerSec);

      Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);
    }

    // Log unoptimized setpoints
    Logger.recordOutput("SwerveChassisSpeeds/Input", speeds);
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i], i);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  public Optional<Pose2d> getLastTrajTarget() {
    return lastTrajTarget;
  }

  public void addTrajTarget(Pose2d pose) {
    lastTrajTarget = Optional.of(pose);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(Voltage output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  /**
   * Creates a command that stops the drive train from moving
   *
   * <p>The command simply calls {@link #stop()} and ends immediately
   *
   * @return A command that calls {@link #stop()}
   */
  public Command stopCommand() {
    return runOnce(this::stop).withName("Stop Drivetrain");
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = moduleTranslations[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /**
   * Creates a command that stops the drive train from moving with the wheels positioned in an X
   * shape
   *
   * <p>The command simply calls {@link #stopWithX()} and ends immediately
   *
   * @return A command that calls {@link #stopWithX()}
   */
  public Command stopWithXCommand() {
    return runOnce(this::stop).withName("Stop Drivetrain X");
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(Volts.zero()))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction).withTimeout(Seconds.of(5)));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(Volts.zero()))
        .withTimeout(1.0)
        .andThen(sysId.dynamic(direction).withTimeout(Seconds.of(3)));
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  public SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  public SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rad/sec. */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Resets the current odometry pose. */
  public void setPose(Pose2d pose) {
    resetSimulationPoseCallback.accept(pose);
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear speed in meters per sec. */
  public LinearVelocity getMaxLinearSpeedMetersPerSec() {
    return maxSpeedMetersPerSec;
  }

  /** Returns the maximum angular speed in radians per sec. */
  public AngularVelocity getMaxAngularSpeedRadPerSec() {
    // todo: Properly reconcile these types
    return RadiansPerSecond.of(
        maxSpeedMetersPerSec.in(MetersPerSecond)
            / driveBaseRadius.in(Meters)
            * angularSpeedLimitMultiplier);
  }

  // Set up SysId routines
  @Override
  public void exportDevelopmentAutonomous(LoggedDashboardChooser<Command> autoChooser) {
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(this));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(this));

    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)", sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)", sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }
}
