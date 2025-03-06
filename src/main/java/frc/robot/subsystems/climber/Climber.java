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

  // private final Servo servomotor;
  private final ClimberIO climberIO;
  private final ClimberIOInputsAutoLogged climberInput = new ClimberIOInputsAutoLogged();

  @AutoLogOutput(key = "Climber/CurrentLimitHit")
  private int currentLimitCycles = 0;

  @AutoLogOutput(key = "Climber/State")
  private State state = State.Stopped;

  /** Models the last direction */
  private enum State {
    Forward,
    Reverse,
    Stopped,
  }

  public Climber(ClimberIO climberIO) {
    this.climberIO = climberIO;
    registerTestableModule("Climber Motor", climberIO, Units.Volts.of(-4.0), Units.Volts.of(4.0));
  }

  @Override
  public void periodic() {
    // Read inputs from each motor
    climberIO.updateInputs(climberInput);
    Logger.processInputs("Climber", climberInput);

    // Handle current limiting
    {
      if (climberInput.currentSupplyAmps.gt(ClimberConstants.softCurrentLimit)) {
        currentLimitCycles += 1;
      } else {
        currentLimitCycles = 0;
      }

      boolean currentLimitHit = currentLimitCycles > ClimberConstants.softCurrentLimitMaxCycles;
      if (currentLimitHit) {
        // TODO: Is stopping the desired behaivor?
        stop();
        Log.log("Climber hit high current, stopping");
      }
    }

    // Handle limit switches
    {
      if (climberInput.forwardLimitSwitch && state == State.Forward) {
        stop();
      }
      if (climberInput.reverseLimitSwitch && state == State.Reverse) {
        stop();
      }
    }

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();
    }
  }

  public void retract() {
    openLoop(ClimberConstants.retract);
  }

  public void extend() {
    openLoop(ClimberConstants.extend);
  }

  public void stop() {
    openLoop(Volts.zero());
  }

  public Command retractCommand() {
    return startEnd(this::retract, this::stop).until(() -> state == State.Stopped);
  }

  public Command extendCommand() {
    return startEnd(this::extend, this::stop).until(() -> state == State.Stopped);
  }

  public Command stopCommand() {
    return runOnce(this::stop);
  }

  /**
   * Run all the specified motor in open loop mode
   *
   * <p>The motor int must be {@link Climber#ARM_IDX}
   *
   * @param motor The index of the motor to run
   * @param voltage The open loop voltage
   */
  public void openLoop(Voltage voltage) {
    climberIO.setOpenLoop(voltage);

    double volts = voltage.in(Volts);
    if (volts > 0.0) {
      state = State.Forward;
    } else if (volts < 0.0) {
      state = State.Reverse;
    } else {
      state = State.Stopped;
    }
  }

  // public Command servoClose() {
  // return this.runOnce(
  // () -> {
  // this.servomotor.set(1.0);
  // });
  // }
  //
  // public Command servoOpen() {
  // return this.runOnce(
  // () -> {
  // this.servomotor.set(0);
  // });
  // }
}
