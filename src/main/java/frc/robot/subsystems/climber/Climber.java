package frc.robot.subsystems.climber;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * This subsystem handles the climber
 *
 * <p>In the case of real hardware, it involves two SRX DC motor controllers
 */
public class Climber extends SubsystemDM {
  private static final int SPEAR_IDX = 0;
  private static final int ARM_IDX = 1;

  private final ClimberIO[] climberIOs;
  private final ClimberIOInputsAutoLogged[] climberInputs;

  @AutoLogOutput(key = "Climber/CurrentLimitHit")
  private final int[] currentLimitCycles;

  @AutoLogOutput(key = "Climber/State")
  private final State[] state;

  /** Models the last direction */
  private enum State {
    Forward,
    Reverse,
    Stopped,
  }

  public Climber(ClimberIO spear, ClimberIO arm) {
    climberIOs = new ClimberIO[] {spear, arm};

    registerTestableModule("Climber Motor Spear", spear, Units.Volts.of(-4.0), Units.Volts.of(4.0));
    registerTestableModule("Climber Motor Arm", arm, Units.Volts.of(-4.0), Units.Volts.of(4.0));

    this.climberInputs = new ClimberIOInputsAutoLogged[climberIOs.length];
    this.currentLimitCycles = new int[climberIOs.length];
    this.state = new State[climberIOs.length];

    for (int i = 0; i < climberIOs.length; i++) {
      // Initialize the array of inputs
      this.climberInputs[i] = new ClimberIOInputsAutoLogged();
      this.state[i] = State.Stopped;
    }
  }

  @Override
  public void periodic() {
    // Read inputs from each motor
    boolean[] currentLimitHit = new boolean[climberIOs.length];
    for (int motorIdx = 0; motorIdx < climberIOs.length; motorIdx++) {
      var input = climberInputs[motorIdx];
      climberIOs[motorIdx].updateInputs(input);
      Logger.processInputs("Climber/Motor" + motorIdx, input);

      // Handle current limiting
      {
        if (input.currentSupplyAmps.gt(ClimberConstants.softCurrentLimit)) {
          currentLimitCycles[motorIdx] += 1;
        } else {
          currentLimitCycles[motorIdx] = 0;
        }

        currentLimitHit[motorIdx] =
            currentLimitCycles[motorIdx] > ClimberConstants.softCurrentLimitMaxCycles;
        if (currentLimitHit[motorIdx]) {
          // TODO: Is stopping the desired behaivor?
          stop(motorIdx);
          Log.log("Climber hit high current, stopping");
        }
      }

      // Handle limit switches
      {
        if (input.forwardLimitSwitch && state[motorIdx] == State.Forward) {
          stop(motorIdx);
        }
        if (input.reverseLimitSwitch && state[motorIdx] == State.Reverse) {
          stop(motorIdx);
        }
      }
    }

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();
    }
  }

  public void retractSpear() {
    openLoop(SPEAR_IDX, ClimberConstants.retract);
  }

  public void extendSpear() {
    openLoop(SPEAR_IDX, ClimberConstants.extend);
  }

  public void stopSpear() {
    openLoop(SPEAR_IDX, Volts.zero());
  }

  public void retractArm() {
    openLoop(ARM_IDX, ClimberConstants.retract);
  }

  public void extendArm() {
    openLoop(ARM_IDX, ClimberConstants.extend);
  }

  public void stopArm() {
    openLoop(ARM_IDX, Volts.zero());
  }

  public void stop(int motor) {
    openLoop(motor, Units.Volts.zero());
  }

  public void stop() {
    for (int i = 0; i < climberIOs.length; i++) {
      openLoop(i, Units.Volts.zero());
    }
  }

  public Command retractSpearCommand() {
    return startEnd(this::retractSpear, this::stopSpear)
        .until(() -> state[SPEAR_IDX] == State.Stopped);
  }

  public Command extendSpearCommand() {
    return startEnd(this::extendSpear, this::stopSpear)
        .until(() -> state[SPEAR_IDX] == State.Stopped);
  }

  public Command retractArmCommand() {
    return startEnd(this::retractArm, this::stopArm).until(() -> state[ARM_IDX] == State.Stopped);
  }

  public Command extendArmCommand() {
    return startEnd(this::extendArm, this::stopArm).until(() -> state[ARM_IDX] == State.Stopped);
  }

  public Command stopCommand() {
    return runOnce(this::stop);
  }

  /**
   * Run all the specified motor in open loop mode
   *
   * <p>The motor int must be either {@link Climber#SPEAR_IDX} or {@link Climber#ARM_IDX}
   *
   * @param motor The index of the motor to run
   * @param voltage The open loop voltage
   */
  public void openLoop(int motor, Voltage voltage) {
    climberIOs[motor].setOpenLoop(voltage);

    double volts = voltage.in(Volts);
    State state;
    if (volts > 0.0) {
      state = State.Forward;
    } else if (volts < 0.0) {
      state = State.Reverse;
    } else {
      state = State.Stopped;
    }
    this.state[motor] = state;
  }
}
