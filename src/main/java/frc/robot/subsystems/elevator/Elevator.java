package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This subsystem handles the elevator movement
 *
 * <p>In the case of real hardware, it involved the sholder motor and a can coder
 */
public class Elevator extends SubsystemDM {
  private final ElevatorIO elevatorIO;
  private final ElevatorIOInputsAutoLogged elevatorInputs = new ElevatorIOInputsAutoLogged();
  private final SysIdRoutine sysId;
  private final Alert badHomeAlert =
      new Alert(
          "Hit current limit while homing elevator. Home may be set incorrectly.",
          AlertType.kWarning);

  @AutoLogOutput(key = "Elevator/State")
  private State state = State.Homing;

  private int currentLimitCycles = 0;

  /** Modeles the state of the elevator */
  private enum State {
    Homing,
    Ready
  }

  public Elevator(ElevatorIO elevatorIO) {
    this.elevatorIO = elevatorIO;

    // Registers the sholder motor for open loop testing
    registerTestableModule("Elevator Motor", elevatorIO, Units.Volts.of(-4.0), Units.Volts.of(4.0));

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Time.ofBaseUnits(3.0, Seconds),
                (state) -> Logger.recordOutput("Elevator/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism((voltage) -> elevatorIO.setOpenLoop(voltage), null, this));
  }

  @Override
  public void periodic() {
    // Read inputs from motor
    elevatorIO.updateInputs(elevatorInputs);
    Logger.processInputs("Elevator", elevatorInputs);

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();
      state = State.Homing;
      badHomeAlert.set(false);

      // ---- No other code in periodic below this runs while disabled ----
      return;
    }

    // Handle current limiting
    if (elevatorInputs.connected) {
      double currentLimit =
          state == State.Homing
              ? ElevatorConstants.maxHomingCurrent
              : ElevatorConstants.maxCurrentSoft;
      if (elevatorInputs.currentSupplyAmps > currentLimit) {
        currentLimitCycles += 1;
      } else {
        currentLimitCycles = 0;
      }
      boolean currentLimitHit = currentLimitCycles > ElevatorConstants.currentLimitMaxCycles;

      if (state == State.Homing) {
        elevatorIO.setOpenLoop(ElevatorConstants.homeOpenLoopPower);

        if (currentLimitHit) {
          badHomeAlert.set(true);
        }

        if (elevatorInputs.reverseLimitSwitch || currentLimitHit) {
          elevatorIO.setHome();
          stop();
          state = State.Ready;
        } else {
          // Not yet homed
        }
      }

      if (currentLimitHit) {
        Log.log("Elevator hit current limit");
      }
      Logger.recordOutput("Elevator/CurrentLimitHit", currentLimitHit);
    } else {
      currentLimitCycles = 0;
    }
  }

  /**
   * Sets the height setpoint for the elevator
   *
   * @param meters The new setpoint
   */
  public void setHeightMeters(double meters) {
    meters = MathUtil.clamp(meters, ElevatorConstants.bottomLimit, ElevatorConstants.topLimit);

    Logger.recordOutput("Elevator/LastSetpoint", meters);
    elevatorIO.setHeightMeters(meters);
  }

  /**
   * Sets the height setpoint for the elevator
   *
   * @return The current height of the elevator
   */
  public double getHeightMeters() {
    return elevatorInputs.positionMeters;
  }

  /** Stop the motor from moving */
  public void stop() {
    elevatorIO.setOpenLoop(Units.Volts.zero());
  }

  /** Start homing the elevator */
  public void home() {
    state = State.Homing;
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

  /**
   * Creates a command that homes the elevator
   *
   * <p>The command simply calls {@link #home()} and ends immediately
   *
   * @return A command that calls {@link #home()}
   */
  public Command homeCommand() {
    return runOnce(this::home);
  }

  /**
   * Creates a command that homes the elevator and waits until it stops
   *
   * <p>The command calls {@link #home()} and waits until the elevator hits home
   *
   * @return A command that calls {@link #home()}
   */
  public Command homeBlockingCommand() {
    return runOnce(this::home).andThen(Commands.waitUntil(() -> state == State.Ready));
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> {
          elevatorIO.setOpenLoop(Units.Volts.zero());
          state = State.Ready;
        })
        .withTimeout(0.5)
        .andThen(sysId.quasistatic(direction))
        .beforeStarting(
            () -> {
              if (elevatorIO instanceof ElevatorIOFalcon falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (elevatorIO instanceof ElevatorIOFalcon falcon) {
                falcon.disableOpenLoopSoftwareLimitSwitches();
              }
            });
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> {
          elevatorIO.setOpenLoop(Units.Volts.zero());
          state = State.Ready;
        })
        .withTimeout(0.5)
        .andThen(sysId.dynamic(direction))
        .beforeStarting(
            () -> {
              if (elevatorIO instanceof ElevatorIOFalcon falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (elevatorIO instanceof ElevatorIOFalcon falcon) {
                falcon.disableOpenLoopSoftwareLimitSwitches();
              }
            });
  }

  // Set up SysId routines
  @Override
  public void exportDevelopmentAutonomous(LoggedDashboardChooser<Command> autoChooser) {
    autoChooser.addOption(
        "Elevator SysId (Quasistatic Forward)", sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Elevator SysId (Quasistatic Reverse)", sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Elevator SysId (Dynamic Forward)", sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Elevator SysId (Dynamic Reverse)", sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }
}
