package frc.robot.subsystems.climber;

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.climber.ClimberIO.RatchetState;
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
  private final ClimberIO climberIO;
  private final ClimberIOInputsAutoLogged climberInput = new ClimberIOInputsAutoLogged();
  private final Alert badHomeAlert =
      new Alert(
          "Climber home not set, reverse climber until limit switch is hit", AlertType.kWarning);

  @AutoLogOutput(key = "Climber/CurrentLimitHit")
  private int currentLimitCycles = 0;

  @AutoLogOutput(key = "Climber/State")
  private State state = State.Stopped;

  @AutoLogOutput(key = "Climber/HasOrigin")
  private boolean hasOrigin = false;

  /** Models the last direction */
  private enum State {
    Forward,
    Reverse,
    Stopped,
    ClosedLoop
  }

  public Climber(ClimberIO climberIO) {
    this.climberIO = climberIO;
    registerTestableModule("Climber Motor", climberIO, Units.Volts.of(-4.0), Units.Volts.of(4.0));

    badHomeAlert.set(true);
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

    // Handle reaching setpoint
    boolean atClosedLoopSetpoint =
        state == State.ClosedLoop
            && Math.abs(
                    climberInput.position.minus(climberInput.lastPositionSetpoint).in(Rotations))
                < ClimberConstants.positionTolerance;
    if (atClosedLoopSetpoint) {
      state = State.Stopped;
    }

    // Handle limit switches
    {
      if (climberInput.forwardLimitSwitch && state == State.Forward) {
        stop();
      }
      if (climberInput.reverseLimitSwitch && state == State.Reverse) {
        stop();

        hasOrigin = true;
        climberIO.setHome();
        badHomeAlert.set(false);
      }
    }

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();
    }
  }

  public boolean isHomed() {
    return climberInput.reverseLimitSwitch;
  }

  private void retract() {
    openLoop(ClimberConstants.retract);
    unlockRatchet();
  }

  private void extend() {
    openLoop(ClimberConstants.extend);
    unlockRatchet();
  }

  private void stop() {
    openLoop(Volts.zero());
    lockRatchet();
  }

  private void lockRatchet() {
    climberIO.setRatchet(RatchetState.Locked);
  }

  private void unlockRatchet() {
    climberIO.setRatchet(RatchetState.Unlocked);
  }

  public Command retractCommand() {
    return runOnce(this::unlockRatchet)
        .andThen(Commands.waitSeconds(0.25))
        .andThen(startEnd(this::retract, this::stop).until(() -> state == State.Stopped))
        .handleInterrupt(this::lockRatchet);
  }

  public Command extendCommand() {
    return runOnce(this::unlockRatchet)
        .andThen(Commands.waitSeconds(0.25))
        .andThen(startEnd(this::extend, this::stop).until(() -> state == State.Stopped))
        .handleInterrupt(this::lockRatchet);
  }

  public Command goToCommand(Angle len) {
    return runOnce(() -> goToPosition(len))
        .andThen(Commands.idle(this).until(() -> state == State.Stopped));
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

  public void goToPosition(Angle angle) {
    if (!hasOrigin) {
      return;
    }

    // FIXME: need to implement controlling the latch here
    // climberIO.goToPosition(angle);
    state = State.ClosedLoop;
  }
}
