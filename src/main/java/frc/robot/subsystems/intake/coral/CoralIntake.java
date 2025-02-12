package frc.robot.subsystems.intake.coral;

import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.SubsystemDM;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class CoralIntake extends SubsystemDM {
  private final CoralIntakeIO[] coralIntakeIOs;
  private final CoralIntakeIOInputsAutoLogged[] coralIntakeInputs;
  private final SysIdRoutine sysId;

  private State state = State.Stopped;
  private int currentLimitCycles = 0;

  private enum State {
    Forward,
    Reverse,
    Stopped
  }

  public CoralIntake(CoralIntakeIO... coralIntakeIO) {
    this.coralIntakeIOs = coralIntakeIO;
    this.coralIntakeInputs = new CoralIntakeIOInputsAutoLogged[coralIntakeIO.length];

    // I love java :(
    for (int i = 0; i < coralIntakeIOs.length; i++) {
      this.coralIntakeInputs[i] = new CoralIntakeIOInputsAutoLogged();

      CoralIntakeIO module = coralIntakeIO[i];
      registerTestableModule("Coral Motor " + i, module, Units.Volts.of(-4.0), Units.Volts.of(4.0));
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
    for (int i = 0; i < coralIntakeIOs.length; i++) {
      coralIntakeIOs[i].updateInputs(coralIntakeInputs[i]);
      Logger.processInputs("CoralIntake/Motor" + i, coralIntakeInputs[i]);
    }

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();

      // ---- No other code in periodic below this runs while disabled ----
      return;
    }

    boolean atCurrentLimit = false;
    for (var input : coralIntakeInputs) {
      if (input.connected) {
        atCurrentLimit |= input.currentSupplyAmps > CoralIntakeConstants.fullyInCurrent;
      }
    }

    if (atCurrentLimit /* && state == State.Reverse */) {
      currentLimitCycles += 1;
    } else {
      currentLimitCycles = 0;
    }

    if (currentLimitCycles > CoralIntakeConstants.fullyInCurrentLimitMaxCycles) {
      stop();
    }
  }

  public void intake() {
    openLoopAll(CoralIntakeConstants.reversePower);
  }

  public void eject() {
    openLoopAll(CoralIntakeConstants.forwardPower);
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
    for (CoralIntakeIO io : coralIntakeIOs) {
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
        "Coral SysId (Quasistatic Forward)", sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Coral SysId (Quasistatic Reverse)", sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Coral SysId (Dynamic Forward)", sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Coral SysId (Dynamic Reverse)", sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }
}
