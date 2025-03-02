package frc.robot.subsystems.intake.end_effector;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;
import frc.robot.util.assembly.Assembly;
import frc.robot.util.assembly.Component;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This subsystem handles the rotation of the end effector
 *
 * <p>In the case of real hardware, it involved the shoulder motor and a can coder
 */
public class EndEffector extends SubsystemDM {
  private final EndEffectorIO endEffectorIO;
  private final EndEffectorIOInputsAutoLogged endEffectorInputs =
      new EndEffectorIOInputsAutoLogged();
  private final Assembly<AngleUnit> assembly;
  private final SysIdRoutine sysId;
  private final Alert badHomeAlert =
      new Alert(
          "Hit current limit while homing end effector. Home may be set incorrectly.",
          AlertType.kWarning);

  /** Modeles the state of the end effector */
  private enum State {
    Homing,
    Stopped,
    Forward,
    Reverse,
    ClosedLoop,
  }

  private State state = State.Homing;
  private int currentLimitCycles = 0;
  boolean currentLimitHit = currentLimitCycles > EndEffectorConstants.currentLimitSoftMaxCycles;

  public EndEffector(EndEffectorIO endEffectorIO) {
    this.endEffectorIO = endEffectorIO;

    assembly =
        new Assembly<>(this, this::getAngle, endEffectorIO::setAngle)
            // End effector
            .addComponent(new Component(this::getRelativePose));

    // Registers the sholder motor for open loop testing
    registerTestableModule("End Effector", endEffectorIO, Volts.of(-4.0), Volts.of(4.0));

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Time.ofBaseUnits(4.0, Seconds),
                (state) -> Logger.recordOutput("EndEffector/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism((voltage) -> setOpenLoop(voltage), null, this));
  }

  /**
   * Returns the relative pose of the end effector respect to its parent (the last elevator stage)
   */
  private Transform3d getRelativePose() {
    Translation3d rotationOrigin = new Translation3d(0.295, -0.11, 0.28);
    Rotation3d rotation = new Rotation3d(Radians.zero(), getAngle().unaryMinus(), Radians.zero());

    return new Transform3d(Translation3d.kZero.rotateAround(rotationOrigin, rotation), rotation);
  }

  @Override
  public void periodic() {
    // Read inputs from motor
    endEffectorIO.updateInputs(endEffectorInputs);
    Logger.processInputs("EndEffector", endEffectorInputs);

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();

      // ---- No other code in periodic below this runs while disabled ----
      return;
    }

    assembly.periodic();

    // Handle current limiting
    if (endEffectorInputs.connected) {
      Current currentLimit = EndEffectorConstants.maxCurrentSoft;
      if (endEffectorInputs.currentSupplyAmps.gt(currentLimit)) {
        currentLimitCycles += 1;
      } else {
        currentLimitCycles = 0;
      }
      currentLimitHit = currentLimitCycles > EndEffectorConstants.currentLimitSoftMaxCycles;

      if (currentLimitHit) {
        // Currently we only log as the motor controller handles current limiting itself
        Log.log("End Effector hit high current");
      }
      Logger.recordOutput("EndEffector/CurrentLimitHit", currentLimitHit);
    } else {
      currentLimitCycles = 0;
    }
    if (state == State.Homing) {
      setOpenLoop(EndEffectorConstants.homeOpenLoopPower);
      Log.logf("Homing\n");

      if (currentLimitHit) {
        badHomeAlert.set(true);
      }

      if (EndEffectorConstants.topLimit == getAngle() || currentLimitHit) {
        endEffectorIO.setHome();
        stop();
        state = State.Stopped;
      } else {
        // Not yet homed
      }
    }

    // Check if we have reached our setpoint

    if (state == State.ClosedLoop) {
      if (assembly.isAtSetpoint(EndEffectorConstants.closedLoopSetpointTolerance)) {
        state = State.Stopped;
      }
    }
  }

  public Assembly<AngleUnit> getAssembly() {
    return assembly;
  }

  /**
   * Sets the target setpoint for the end effector sholder motor
   *
   * @param angle The new angle setpoint
   */
  public void setAngle(Angle angle) {
    // Get the angle in radians and normalize it
    double rad = MathUtil.angleModulus(angle.in(Radians));

    // Clamp the angle to be within the legal range
    rad =
        MathUtil.clamp(
            rad,
            EndEffectorConstants.bottomLimit.in(Radians),
            EndEffectorConstants.topLimit.in(Radians));

    // Record the setpoint in the telemetry
    Logger.recordOutput("EndEffector/LastSetpoint", rad);
    Log.logf(
        "Post Clamp Angle: %f, Actual Angle: %f, Pre Clamp Angle: %f",
        rad * 10 / Math.PI, getAngle().in(Degrees), angle.in(Degrees));

    // Send the new setpoint to the motor
    assembly.updateSetpoint(angle);

    state = State.ClosedLoop;
  }

  /**
   * Read the current angle of the end effector sholder motor
   *
   * @return The current angle of the end effector
   */
  public Angle getAngle() {
    return endEffectorInputs.position;
  }

  public Command goToCommand(Angle angle) {
    return runOnce(() -> setAngle(angle))
        .andThen(Commands.idle(this).until(() -> state == State.Stopped));
  }

  private void setOpenLoop(Voltage voltage) {
    assembly.clearSetpoint();
    endEffectorIO.setOpenLoop(voltage);

    double volts = voltage.in(Volts);
    if (volts > 0.0) {
      state = State.Forward;
    } else if (volts < 0.0) {
      state = State.Reverse;
    } else {
      state = State.Stopped;
    }
  }

  /** Stop the motor from moving */
  public void stop() {
    setOpenLoop(Volts.zero());
  }

  /**
   * Creates a command that stops the motor from moving
   *
   * <p>The command simply calls {@link #stop()} and ends immediately
   *
   * @return A command that calls {@link #stop()}
   */
  public Command stopCommand() {
    return runOnce(this::stop);
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(this::stop)
        .withTimeout(0.5)
        .andThen(sysId.quasistatic(direction))
        .beforeStarting(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOFalcon falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOFalcon falcon) {
                falcon.disableOpenLoopSoftwareLimitSwitches();
              }
            });
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(this::stop)
        .withTimeout(0.5)
        .andThen(sysId.dynamic(direction))
        .withTimeout(1.5)
        .beforeStarting(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOFalcon falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOFalcon falcon) {
                falcon.disableOpenLoopSoftwareLimitSwitches();
              }
            });
  }

  // Set up SysId routines
  @Override
  public void exportDevelopmentAutonomous(LoggedDashboardChooser<Command> autoChooser) {
    autoChooser.addOption(
        "End Effector SysId (Quasistatic Forward)",
        sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "End Effector SysId (Quasistatic Reverse)",
        sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "End Effector SysId (Dynamic Forward)", sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "End Effector SysId (Dynamic Reverse)", sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }
}
