package frc.robot.subsystems.intake.algae;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.SubsystemDM;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class AlgaeIntake extends SubsystemDM {
  private final AlgaeIntakeIO[] algaeIntakeIOs;
  private final AlgaeIntakeIOInputsAutoLogged[] algaeIntakeInputs;
  private final SysIdRoutine sysId;

  private State state = State.Stopped;
  private int reverseCurrentLimitCycles = 0;

  private enum State {
    Forward,
    Reverse,
    Stopped
  }

  public AlgaeIntake(AlgaeIntakeIO... algaeIntakeIO) {
    this.algaeIntakeIOs = algaeIntakeIO;
    this.algaeIntakeInputs = new AlgaeIntakeIOInputsAutoLogged[algaeIntakeIO.length];

    // I love java :(
    for (int i = 0; i < algaeIntakeIOs.length; i++) {
      this.algaeIntakeInputs[i] = new AlgaeIntakeIOInputsAutoLogged();

      AlgaeIntakeIO module = algaeIntakeIOs[i];
      registerTestableModule("Algae Motor " + i, module, Units.Volts.of(-4.0), Units.Volts.of(4.0));
    }

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Time.ofBaseUnits(3.0, Units.Seconds),
                (state) -> Logger.recordOutput("AlgaeIntake/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism((voltage) -> openLoopAll(voltage), null, this));
  }

  @Override
  public void periodic() {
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
        atCurrentLimit |= input.currentSupplyAmps > AlgaeIntakeConstants.fullyInCurrent;
      }
    }

    if (atCurrentLimit && state == State.Reverse) {
      reverseCurrentLimitCycles += 1;
    } else {
      reverseCurrentLimitCycles = 0;
    }

    if (reverseCurrentLimitCycles > AlgaeIntakeConstants.fullyInCurrentLimitMaxCycles) {
      stop();
    }
  }

  public void intake() {
    openLoopAll(AlgaeIntakeConstants.reversePower);
  }

  public void eject() {
    openLoopAll(AlgaeIntakeConstants.forwardPower);
  }

  public void stop() {
    openLoopAll(Units.Volts.zero());
  }

  public Command startIntakeCommand() {
    return runOnce(this::intake);
  }

  public Command startEjectCommand() {
    return runOnce(this::eject);
  }

  public Command intakeCommand() {
    return startEnd(this::intake, this::stop);
  }

  public Command ejectCommand() {
    return startEnd(this::eject, this::stop);
  }

  public Command stopCommand() {
    return runOnce(this::stop);
  }

  void openLoopAll(Voltage voltage) {
    for (AlgaeIntakeIO io : algaeIntakeIOs) {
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
        "Algae SysId (Quasistatic Forward)", sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Algae SysId (Quasistatic Reverse)", sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Algae SysId (Dynamic Forward)", sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Algae SysId (Dynamic Reverse)", sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }
}
