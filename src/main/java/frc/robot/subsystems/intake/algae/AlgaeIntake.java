package frc.robot.subsystems.intake.algae;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.MultUnit;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.Elastic;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This subsystem handles the algae intake
 *
 * <p>In the case of real hardware, it involves two SRX DC motor controllers
 */
public class AlgaeIntake extends SubsystemDM {
  private final AlgaeIntakeIO[] algaeIntakeIOs;
  private final AlgaeIntakeIOInputsAutoLogged[] algaeIntakeInputs;
  private final SysIdRoutine sysId;
  private final Elastic.Notification notificationAlgaeSeen =
      new Elastic.Notification(
          Elastic.Notification.NotificationLevel.INFO,
          "Algae Seen",
          "Intake current limit triggered");

  @AutoLogOutput(key = "AlgaeIntake/State")
  private State state = State.Stopped;

  private int reverseCurrentLimitCycles = 0;

  // State used to guess if we are still holding the algae
  // TODO: Should this be cleared on enable?
  private boolean hasAlgae = false;
  private double outputVoltageIntegrater = 0.0; // In volt seconds

  /** Models the last direction */
  private enum State {
    Forward,
    Reverse,
    Stopped
  }

  public AlgaeIntake(AlgaeIntakeIO... algaeIntakeIO) {
    this.algaeIntakeIOs = algaeIntakeIO;
    this.algaeIntakeInputs = new AlgaeIntakeIOInputsAutoLogged[algaeIntakeIO.length];

    for (int i = 0; i < algaeIntakeIOs.length; i++) {
      // Initialize the array of inputs
      this.algaeIntakeInputs[i] = new AlgaeIntakeIOInputsAutoLogged();

      // Register each motor in the open loop testing mode
      AlgaeIntakeIO module = algaeIntakeIOs[i];
      registerTestableModule("Algae Motor " + i, module, Volts.of(-4.0), Volts.of(4.0));
    }

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Time.ofBaseUnits(3.0, Seconds),
                (state) -> Logger.recordOutput("AlgaeIntake/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism((voltage) -> openLoopAll(voltage), null, this));
  }

  @Override
  public void periodic() {
    // Read inputs from each motor
    for (int i = 0; i < algaeIntakeIOs.length; i++) {
      algaeIntakeIOs[i].updateInputs(algaeIntakeInputs[i]);
      Logger.processInputs("AlgaeIntake/Motor" + i, algaeIntakeInputs[i]);
    }

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();

      // ---- No other code in periodic below this runs while disabled ----
      return;
    }

    boolean atCurrentLimit = false;
    for (var input : algaeIntakeInputs) {
      if (input.connected) {
        atCurrentLimit |=
            input.currentSupplyAmps.in(Amps) > AlgaeIntakeConstants.fullyInCurrent.in(Amps);
      }
    }

    // Handle current limiting
    if (atCurrentLimit && state == State.Reverse) {
      reverseCurrentLimitCycles += 1;
    } else {
      reverseCurrentLimitCycles = 0;
    }

    if (reverseCurrentLimitCycles > AlgaeIntakeConstants.fullyInCurrentLimitMaxCycles) {
      stop();
      Log.log("Algae intake hit high current, stopping");

      // Assume we now have an algae
      hasAlgae = true;
      outputVoltageIntegrater = 0.0;
      Elastic.sendNotification(notificationAlgaeSeen);
    }

    if (hasAlgae) {
      double avgOutputVoltage = 0.0;
      for (int i = 0; i < algaeIntakeIOs.length; i++) {
        avgOutputVoltage += algaeIntakeInputs[i].appliedVolts.in(Volts);
      }
      outputVoltageIntegrater += avgOutputVoltage / algaeIntakeIOs.length * 0.02;

      if (outputVoltageIntegrater < 0.0) {
        outputVoltageIntegrater = 0.0;
      }

      if (outputVoltageIntegrater
          > AlgaeIntakeConstants.coralOutThreshold.in(MultUnit.combine(Volts, Seconds))) {
        hasAlgae = false;
        outputVoltageIntegrater = 0.0;
      }
    }
  }

  /** Returns our *best effort* guess of we we currently have an algae in the intake */
  public boolean hasAlgae() {
    return hasAlgae;
  }

  public void setHasAlgae(boolean hasAlgae) {
    this.hasAlgae = hasAlgae;
    this.outputVoltageIntegrater = 0.0;
  }

  /** Starts spinning the algae intake wheels in */
  public void intake() {
    openLoopAll(AlgaeIntakeConstants.reversePower);
  }

  /** Starts spinning the algae intake wheels out */
  public void eject() {
    openLoopAll(AlgaeIntakeConstants.forwardPower);
  }

  /**
   * Creates a command that starts spinning the algae intake in and does not stop the intake
   *
   * <p>The command simply calls {@link #intake()} and ends immediately In general, {@link
   * #intakeCommand()} should be prefered
   *
   * @return A command that calls {@link #intake()}
   */
  public void stop() {
    openLoopAll(Volts.zero());
  }

  /**
   * Creates a command that starts spinning the algae intake in and does not stop the intake
   *
   * <p>The command simply calls {@link #intake()} and ends immediately In general, {@link
   * #intakeCommand()} should be prefered
   *
   * @return A command that calls {@link #intake()}
   */
  public Command startIntakeCommand() {
    return runOnce(this::intake);
  }

  /**
   * Creates a command that starts spinning the algae intake out and does not stop the intake
   *
   * <p>The command simply calls {@link #eject()} and ends immediately In genera, {@link
   * #ejectCommand()} should be prefered
   *
   * @return A command that calls {@link #eject()}
   */
  public Command startEjectCommand() {
    return runOnce(this::eject);
  }

  /**
   * Creates a command that spins the algae intake in and stops when interrupted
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
   * Creates a command that spins the algae intake out and stops when interrupted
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
   * Creates a command that stops the algae intake
   *
   * <p>The command simply calls {@link #stop()} and ends immediately
   *
   * @return A command that calls {@link #stop()}
   */
  public Command stopCommand() {
    return runOnce(this::stop);
  }

  /**
   * Run all the algae intake motors in open loop mode
   *
   * @param voltage The open loop voltage
   */
  public void openLoopAll(Voltage voltage) {
    for (AlgaeIntakeIO io : algaeIntakeIOs) {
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
        "Algae SysId (Quasistatic Forward)", sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Algae SysId (Quasistatic Reverse)", sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Algae SysId (Dynamic Forward)", sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Algae SysId (Dynamic Reverse)", sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }
}
