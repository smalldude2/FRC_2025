package frc.robot.subsystems.climber;

import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.SubsystemDM;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This subsystem handles the climber
 *
 * <p>
 * In the case of real hardware, it involves two SRX DC motor controllers
 */
public class Climber extends SubsystemDM {
  private final ClimberIO[] climberIOs;
  private final ClimberIOInputsAutoLogged[] climberInputs;
  private final SysIdRoutine sysId;

  @AutoLogOutput(key = "Climber/State")
  private State state = State.Stopped;

  // private int currentLimitCycles = 0;

  /** Models the last direction */
  private enum State {
    Forward,
    Reverse,
    Stopped,
    ClosedLoop
  }

  public Climber(ClimberIO... climberIO) {
    this.climberIOs = climberIO;
    this.climberInputs = new ClimberIOInputsAutoLogged[climberIO.length];

    for (int i = 0; i < climberIOs.length; i++) {
      // Initialize the array of inputs
      this.climberInputs[i] = new ClimberIOInputsAutoLogged();

      // Register each motor in the open loop testing mode
      ClimberIO module = climberIO[i];
      registerTestableModule("Coral Motor " + i, module, Units.Volts.of(-4.0), Units.Volts.of(4.0));
    }

    // Configure SysId
    sysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            null,
            Time.ofBaseUnits(3.0, Seconds),
            (state) -> Logger.recordOutput("Climber/SysIdState", state.toString())),
        new SysIdRoutine.Mechanism((voltage) -> openLoopAll(voltage), null, this));
  }

  @Override
  public void periodic() {
    boolean atClosedLoopSetpoint = state == State.ClosedLoop;

    // Read inputs from each motor
    for (int i = 0; i < climberIOs.length; i++) {
      var input = climberInputs[i];
      climberIOs[i].updateInputs(input);
      Logger.processInputs("Climber/Motor" + i, input);

      // atClosedLoopSetpoint &= Math
      // .abs(input.position - input.lastPositionSetpoint) <
      // ClimberConstants.positionTolerance;
    }

    if (atClosedLoopSetpoint) {
      state = State.Stopped;
    }

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();

      // ---- No other code in periodic below this runs while disabled ----
      return;
    }

    // Handle current limiting
    // {
    // boolean atCurrentLimit = false;
    // for (var input : climberInputs) {
    // if (input.connected) {
    // atCurrentLimit |= input.currentSupplyAmps >
    // ClimberConstants.fullyInCurrent;
    // }
    // }
    //
    // if (atCurrentLimit /* && state == State.Reverse */) {
    // currentLimitCycles += 1;
    // } else {
    // currentLimitCycles = 0;
    // }
    //
    // boolean currentLimitHit = currentLimitCycles >
    // ClimberConstants.fullyInCurrentLimitMaxCycles;
    // if (currentLimitHit) {
    // // TODO: Is stopping the desired behaivor?
    // stop();
    // Log.log("Coral intake hit high current, stopping");
    // }
    // Logger.recordOutput("CorakIntake/CurrentLimitHit", currentLimitHit);
    // }
  }

  /** Starts spinning the climber wheels in */
  public void retract() {
    openLoopAll(ClimberConstants.retract);
  }

  /** Starts spinning the climber wheels out */
  public void extend() {
    openLoopAll(ClimberConstants.extend);
  }

  /** Stops the coral intake wheels */
  public void stop() {
    openLoopAll(Units.Volts.zero());
  }

  /**
   * Creates a command that starts spinning the coral intake in and does not stop
   * the intake
   *
   * <p>
   * The command simply calls {@link #intake()} and ends immediately
   *
   * <p>
   * In general, {@link #intakeCommand()} should be prefered
   *
   * @return A command that calls {@link #intake()}
   */
  public Command startIntakeCommand() {
    return runOnce(this::retract);
  }

  /**
   * Creates a command that starts spinning the coral intake out and does not stop
   * the intake
   *
   * <p>
   * The command simply calls {@link #extend()} and ends immediately
   *
   * <p>
   * In general, {@link #ejectCommand()} should be prefered
   *
   * @return A command that calls {@link #extend()}
   */
  public Command startEjectCommand() {
    return runOnce(this::extend);
  }

  /**
   * Creates a command that advances the intake by the specified distance
   *
   * <p>
   * The command simply calls {@link #advanceBy(Distance)} and ends immediately
   *
   * <p>
   * In general, {@link #advanceByCommand()} should be prefered
   *
   * @return A command that calls {@link #extend()}
   */
  // public Command startAdvanceByCommand(Distance len) {
  // return runOnce(() -> advanceBy(len));
  // }

  /**
   * Creates a command that spins the coral intake in and stops when interrupted
   *
   * <p>
   * The command calls {@link #intake()}, runs indefinitely (until interrupted),
   * and then calls
   * {@link #stop()} when the command ends
   *
   * @return A command for intaking
   */
  public Command intakeCommand() {
    return startEnd(this::retract, this::stop);
  }

  /**
   * Creates a command that spins the coral intake out and stops when interrupted
   *
   * <p>
   * The command calls {@link #extend()}, runs indefinitely (until interrupted),
   * and then calls
   * {@link #stop()} when the command ends
   *
   * @return A command for ejecting
   */
  public Command ejectCommand() {
    return startEnd(this::extend, this::stop);
  }

  /**
   * Creates a command that advances the intake by the specified distance and
   * waits until completion
   *
   * <p>
   * The command calls {@link #advanceBy(Distance)} and then waits for the intake
   * to stop moving
   *
   * <p>
   * Consider using this with a timeout {@link Command#withTimeout(Time)}
   *
   * @return A command that calls {@link #advanceBy(Distance)}
   */
  // public Command advanceByCommand(Distance len) {
  // return runOnce(() -> advanceBy(len)).andThen(Commands.waitUntil(() -> state
  // == State.Stopped));
  // }

  /**
   * Creates a command that stops the coral intake
   *
   * <p>
   * The command simply calls {@link #stop()} and ends immediately
   *
   * @return A command that calls {@link #stop()}
   */
  public Command stopCommand() {
    return runOnce(this::stop);
  }

  /**
   * Run all the coral intake motors in open loop mode
   *
   * @param voltage The open loop voltage
   */
  public void openLoopAll(Voltage voltage) {
    for (ClimberIO io : climberIOs) {
      io.setOpenLoop(voltage);
    }

    double volts = voltage.in(Units.Volts);
    if (volts > 0.0) {
      state = State.Forward;
    } else if (volts < 0.0) {
      state = State.Reverse;
    } else {
      state = State.Stopped;
    }
  }

  // public void advanceBy(Distance len) {
  // for (ClimberIO io : climberIOs) {
  // io.advanceBy(len);
  // }

  // state = State.ClosedLoop;
  // }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> openLoopAll(Units.Volts.zero()))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> openLoopAll(Units.Volts.zero()))
        .withTimeout(1.0)
        .andThen(sysId.dynamic(direction));
  }

  // Set up SysId routines
  @Override
  public void exportDevelopmentAutonomous(LoggedDashboardChooser<Command> autoChooser) {
    autoChooser.addOption(
        "Coral SysId (Quasistatic Forward)", sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Coral SysId (Quasistatic Reverse)", sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Coral SysId (Dynamic Forward)", sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Coral SysId (Dynamic Reverse)", sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }
}
