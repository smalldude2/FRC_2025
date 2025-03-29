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
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.ConnectionAlertHelper;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;
import frc.robot.util.assembly.Assembly;
import frc.robot.util.assembly.Component;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This subsystem handles the rotation of the end effector
 *
 * <p>In the case of real hardware, it involved the sholder motor and a can coder
 */
public class EndEffector extends SubsystemDM {
  private final EndEffectorIO endEffectorIO;
  private final EndEffectorIOInputsAutoLogged endEffectorInputs =
      new EndEffectorIOInputsAutoLogged();
  private final Assembly<AngleUnit> assembly;
  private final SysIdRoutine sysId;

  /** Modeles the state of the end effector */
  private enum State {
    Stopped,
    Forward,
    Reverse,
    ClosedLoop,
  }

  @AutoLogOutput(key = "EndEffector/State")
  private State state = State.Stopped;

  @AutoLogOutput(key = "EndEffector/CurrentLimitCycles")
  private int currentLimitCycles = 0;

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
                Volts.of(5),
                Time.ofBaseUnits(2.5, Seconds),
                (state) -> Logger.recordOutput("EndEffector/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism((voltage) -> setOpenLoop(voltage), null, this));
  }

  /**
   * Returns the relative pose of the end effector respect to its parent (the last elevator stage)
   */
  private Transform3d getRelativePose() {
    Translation3d rotationOrigin = new Translation3d(0.295, -0.11, 0.28);
    Rotation3d rotation =
        new Rotation3d(
            Radians.zero(), getAngle().unaryMinus().minus(Degrees.of(94)), Radians.zero());

    return new Transform3d(Translation3d.kZero.rotateAround(rotationOrigin, rotation), rotation);
  }

  @Override
  public void periodic() {
    // Read inputs from motor
    endEffectorIO.updateInputs(endEffectorInputs);
    Logger.processInputs("EndEffector", endEffectorInputs);

    ConnectionAlertHelper.reportConnected("EndEffector", endEffectorInputs.connected);

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      // stop();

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
      boolean currentLimitHit = currentLimitCycles > EndEffectorConstants.currentLimitSoftMaxCycles;

      if (currentLimitHit) {
        // Currently we only log as the motor controller handles current limiting itself
        Log.log("End Effector hit high current");
      }
      Logger.recordOutput("EndEffector/CurrentLimitHit", currentLimitHit);
    } else {
      currentLimitCycles = 0;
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

    // Send the new setpoint to the motor
    assembly.updateSetpoint(Radians.of(rad));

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
        .andThen(Commands.idle(this).until(() -> state == State.Stopped))
        .withName("GotoEndEffector");
  }

  public Command advanceByCommand(Angle angle) {
    return defer(() -> goToCommand(getAngle().plus(angle))).withName("AdvanceByEndEffector");
  }

  public Command advanceWhileCommand(Angle angle) {
    return run(() -> setAngle(getAngle().plus(angle))).withName("AdvanceWhileEndEffector");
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
    return runOnce(this::stop).withName("StopEndEffector");
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(this::stop)
        .withTimeout(0.5)
        .andThen(sysId.quasistatic(direction))
        .beforeStarting(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOTalonFX falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOTalonFX falcon) {
                falcon.disableOpenLoopSoftwareLimitSwitches();
              }
            });
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(this::stop)
        .withTimeout(0.5)
        .andThen(sysId.dynamic(direction))
        .withTimeout(1.05)
        .beforeStarting(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOTalonFX falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOTalonFX falcon) {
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
