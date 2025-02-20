package frc.robot.subsystems.intake.coral;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.Elastic;
import frc.robot.util.SubsystemDM;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This subsystem handles the coral intake
 *
 * <p>In the case of real hardware, it involves two SRX DC motor controllers
 */
public class CoralIntake extends SubsystemDM {
  private final CoralPresenceSensorIO presenceSensorIO;
  private final PresenceSensorIOInputsAutoLogged presenceSensorInputs;
  private final CoralIntakeIO[] coralIntakeIOs;
  private final CoralIntakeIOInputsAutoLogged[] coralIntakeInputs;
  private final SysIdRoutine sysId;
  // three loop cycles
  private final Debouncer presenceSensorDebouncer = new Debouncer(0.06);
  private final Elastic.Notification notificationCoralSeen =
      new Elastic.Notification(
          Elastic.Notification.NotificationLevel.INFO, "Coral Seen", "Presence sensor triggered");

  @AutoLogOutput(key = "CoralIntake/State")
  private State state = State.Stopped;

  private boolean lastCoralPresent = false;

  // private int currentLimitCycles = 0;

  /** Models the last direction */
  private enum State {
    Forward,
    Reverse,
    Stopped,
    ClosedLoop
  }

  public CoralIntake(CoralPresenceSensorIO presenceSensorIO, CoralIntakeIO... coralIntakeIO) {
    this.presenceSensorIO = presenceSensorIO;
    this.presenceSensorInputs = new PresenceSensorIOInputsAutoLogged();
    this.coralIntakeIOs = coralIntakeIO;
    this.coralIntakeInputs = new CoralIntakeIOInputsAutoLogged[coralIntakeIO.length];

    for (int i = 0; i < coralIntakeIOs.length; i++) {
      // Initialize the array of inputs
      this.coralIntakeInputs[i] = new CoralIntakeIOInputsAutoLogged();

      // Register each motor in the open loop testing mode
      CoralIntakeIO module = coralIntakeIO[i];
      registerTestableModule("Coral Motor " + i, module, Volts.of(-4.0), Volts.of(4.0));
    }

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Time.ofBaseUnits(3.0, Seconds),
                (state) -> Logger.recordOutput("CoralIntake/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism((voltage) -> openLoopAll(voltage), null, this));
  }

  @Override
  public void periodic() {
    boolean atClosedLoopSetpoint = state == State.ClosedLoop;

    presenceSensorIO.updateInputs(presenceSensorInputs);
    Logger.processInputs("CoralIntake/PresenceSensor", presenceSensorInputs);

    // Read inputs from each motor
    for (int i = 0; i < coralIntakeIOs.length; i++) {
      var input = coralIntakeInputs[i];
      coralIntakeIOs[i].updateInputs(input);
      Logger.processInputs("CoralIntake/Motor" + i, input);

      atClosedLoopSetpoint &=
          Math.abs(input.position.in(Radians) - input.lastPositionSetpoint)
              < CoralIntakeConstants.positionTolerance;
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

    // Check for rising edge on coral presence sensor
    boolean coralPresent = presenceSensorDebouncer.calculate(presenceSensorInputs.coralPresent);
    if (coralPresent && !lastCoralPresent) {
      Elastic.sendNotification(notificationCoralSeen);

      switch (state) {
        case Forward -> advanceBy(CoralIntakeConstants.forwardAdvanceDistance);
        case Reverse -> advanceBy(CoralIntakeConstants.reverseAdvanceDistance);
        case Stopped, ClosedLoop -> {}
      }
    }
    lastCoralPresent = coralPresent;

    // Handle current limiting
    // {
    // boolean atCurrentLimit = false;
    // for (var input : coralIntakeInputs) {
    // if (input.connected) {
    // atCurrentLimit |= input.currentSupplyAmps >
    // CoralIntakeConstants.fullyInCurrent;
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
    // CoralIntakeConstants.fullyInCurrentLimitMaxCycles;
    // if (currentLimitHit) {
    // // TODO: Is stopping the desired behaivor?
    // stop();
    // Log.log("Coral intake hit high current, stopping");
    // }
    // Logger.recordOutput("CorakIntake/CurrentLimitHit", currentLimitHit);
    // }
  }

  /** Starts spinning the coral intake wheels in */
  public void intake() {
    openLoopAll(CoralIntakeConstants.reversePower);
  }

  /** Starts spinning the coral intake wheels out */
  public void eject() {
    openLoopAll(CoralIntakeConstants.forwardPower);
  }

  /** Stops the coral intake wheels */
  public void stop() {
    openLoopAll(Volts.zero());
  }

  /**
   * Creates a command that starts spinning the coral intake in and does not stop the intake
   *
   * <p>The command simply calls {@link #intake()} and ends immediately
   *
   * <p>In general, {@link #intakeCommand()} should be prefered
   *
   * @return A command that calls {@link #intake()}
   */
  public Command startIntakeCommand() {
    return runOnce(this::intake);
  }

  /**
   * Creates a command that starts spinning the coral intake out and does not stop the intake
   *
   * <p>The command simply calls {@link #eject()} and ends immediately
   *
   * <p>In general, {@link #ejectCommand()} should be prefered
   *
   * @return A command that calls {@link #eject()}
   */
  public Command startEjectCommand() {
    return runOnce(this::eject);
  }

  /**
   * Creates a command that advances the intake by the specified distance
   *
   * <p>The command simply calls {@link #advanceBy(Distance)} and ends immediately
   *
   * <p>In general, {@link #advanceByCommand()} should be prefered
   *
   * @return A command that calls {@link #eject()}
   */
  public Command startAdvanceByCommand(Distance len) {
    return runOnce(() -> advanceBy(len));
  }

  /**
   * Creates a command that spins the coral intake in and stops when interrupted
   *
   * <p>The command calls {@link #intake()}, runs indefinitely (until interrupted), and then calls
   * {@link #stop()} when the command ends
   *
   * @return A command for intaking
   */
  public Command intakeCommand() {
    return startEnd(this::intake, this::stop);
  }

  /**
   * Creates a command that spins the coral intake out and stops when interrupted
   *
   * <p>The command calls {@link #eject()}, runs indefinitely (until interrupted), and then calls
   * {@link #stop()} when the command ends
   *
   * @return A command for ejecting
   */
  public Command ejectCommand() {
    return startEnd(this::eject, this::stop);
  }

  /**
   * Creates a command that advances the intake by the specified distance and waits until completion
   *
   * <p>The command calls {@link #advanceBy(Distance)} and then waits for the intake to stop moving
   *
   * <p>Consider using this with a timeout {@link Command#withTimeout(Time)}
   *
   * @return A command that calls {@link #advanceBy(Distance)}
   */
  public Command advanceByCommand(Distance len) {
    return runOnce(() -> advanceBy(len)).andThen(Commands.waitUntil(() -> state == State.Stopped));
  }

  /**
   * Creates a command that stops the coral intake
   *
   * <p>The command simply calls {@link #stop()} and ends immediately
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
    for (CoralIntakeIO io : coralIntakeIOs) {
      io.setOpenLoop(voltage);
    }

    double volts = voltage.in(Volts);
    if (volts > 0.0) {
      state = State.Forward;
    } else if (volts < 0.0) {
      state = State.Reverse;
    } else {
      state = State.Stopped;
    }
  }

  public void advanceBy(Distance len) {
    for (CoralIntakeIO io : coralIntakeIOs) {
      io.advanceBy(len);
    }

    state = State.ClosedLoop;
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> openLoopAll(Volts.zero()))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> openLoopAll(Volts.zero())).withTimeout(1.0).andThen(sysId.dynamic(direction));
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
