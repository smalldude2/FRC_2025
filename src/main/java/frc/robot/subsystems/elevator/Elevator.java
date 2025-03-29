package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Millimeters;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.DistanceUnit;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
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
 * This subsystem handles the elevator movement
 *
 * <p>In the case of real hardware, it involved the sholder motor and a can coder
 */
public class Elevator extends SubsystemDM {
  private final ElevatorIO elevatorIO;
  private final ElevatorIOInputsAutoLogged elevatorInputs = new ElevatorIOInputsAutoLogged();
  private final Assembly<DistanceUnit> assembly;
  private final SysIdRoutine sysId;
  private final Alert badHomeAlert =
      new Alert(
          "Home may be set incorrectly. Only re-home if behavior is incorrect", AlertType.kWarning);
  private final Alert needRehomeAlert =
      new Alert("Elevator limit hit unexpectedly, RE-HOME ELEVATOR", AlertType.kWarning);

  @AutoLogOutput(key = "Elevator/State")
  private State state = State.HomingDown;

  @AutoLogOutput(key = "Elevator/CurrentLimitCycles")
  private int currentLimitCycles = 0;

  /** Modeles the state of the elevator */
  private enum State {
    HomingDown,
    HomingUp,
    Stopped,
    Forward,
    Reverse,
    ClosedLoop,
  }

  public Elevator(ElevatorIO elevatorIO) {
    this.elevatorIO = elevatorIO;

    assembly =
        new Assembly<>(this, this::getHeight, elevatorIO::setHeight)
            // Elevator first stage
            .addComponent(new Component(this::getRelativePose))
            // Elevator second stage
            .addComponent(new Component(this::getRelativePose));

    // Registers the sholder motor for open loop testing
    registerTestableModule("Elevator Motor", elevatorIO, Volts.of(-4.0), Volts.of(4.0));

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Time.ofBaseUnits(3.5, Seconds),
                (state) -> Logger.recordOutput("Elevator/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism((voltage) -> setOpenLoop(voltage), null, this));
  }

  /**
   * Returns the relative pose of an elevator stage with respect to its parent, this happens to be
   * the same transform for both stages
   */
  private Transform3d getRelativePose() {
    return new Transform3d(0.0, 0.0, getHeight().in(Meters) / 2.0, Rotation3d.kZero);
  }

  @Override
  public void periodic() {
    // Read inputs from motor
    elevatorIO.updateInputs(elevatorInputs);
    Logger.processInputs("Elevator", elevatorInputs);

    ConnectionAlertHelper.reportConnected("Elevator", elevatorInputs.connected);

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      // if (!isHoming()) {
      // stop();
      // }
      // state = State.Homing;
      // badHomeAlert.set(false);

      // ---- No other code in periodic below this runs while disabled ----
      return;
    }

    if (!isHoming()) {
      assembly.periodic();
    }

    // Handle current limiting
    if (elevatorInputs.connected) {
      Current currentLimit =
          isHoming() ? ElevatorConstants.maxHomingCurrent : ElevatorConstants.maxCurrentSoft;
      if (elevatorInputs.currentSupplyAmps.gt(currentLimit)) {
        currentLimitCycles += 1;
      } else {
        currentLimitCycles = 0;
      }
      boolean currentLimitHit = currentLimitCycles > ElevatorConstants.currentLimitMaxCycles;

      if (isHoming()) {
        if (state == State.HomingDown) {
          setOpenLoop(ElevatorConstants.homeOpenLoopPowerDown);

          if (currentLimitHit) {
            badHomeAlert.set(true);
          }

          // Are we done homing?
          if (elevatorInputs.reverseLimitSwitch || currentLimitHit) {
            state = State.HomingUp;
            stop();
          } else {
            // Not yet homed
          }
        } else if (state == State.HomingUp) {
          setOpenLoop(ElevatorConstants.homeOpenLoopPowerUp);

          if (!elevatorInputs.reverseLimitSwitch) {
            elevatorIO.setHome();
            stop();

            if (assembly.getIdealSetpoint().isPresent()) {
              Log.log("Going to queued Elevator Setpoint");
              state = State.ClosedLoop;
            } else {
              state = State.Stopped;
            }
          } else {
            // Not yet homed
          }
        }
      }

      if (currentLimitHit) {
        Log.log("Elevator hit current limit");
      }
      Logger.recordOutput("Elevator/CurrentLimitHit", currentLimitHit);
    } else {
      currentLimitCycles = 0;
    }

    // Check if we have reached our setpoint
    if (state == State.ClosedLoop) {
      var setpoint = assembly.getIdealSetpoint();
      if (setpoint.isEmpty()) {
        stop();
      }

      if (assembly.isAtSetpoint(ElevatorConstants.closedLoopSetpointTolerance)) {
        state = State.Stopped;
      }

      if (elevatorInputs.reverseLimitSwitch && setpoint.get().lt(elevatorInputs.position)) {
        stop();
        Log.log("Elevator hit limit switch in closed loop mode");
        // if (elevatorInputs.position.minus(setpoint.get()).gt(Centimeters.of(1.5))) {
        // needRehomeAlert.set(true);
        // }
      }
    }

    if (!isHoming()
        && elevatorInputs.reverseLimitSwitch
        && elevatorInputs.position.gt(Millimeters.of(2))) {
      needRehomeAlert.set(true);
    }
  }

  public Assembly<DistanceUnit> getAssembly() {
    return assembly;
  }

  /**
   * Sets the height setpoint for the elevator
   *
   * @param dist The new setpoint
   */
  public void setHeight(Distance dist) {
    dist =
        Meters.of(
            MathUtil.clamp(
                dist.in(Meters),
                ElevatorConstants.bottomLimit.in(Meters),
                ElevatorConstants.topLimit.in(Meters)));

    assembly.updateSetpoint(dist);

    // Setpoint control doesn't work until homing is complete
    // Make sure a setpoint call doesn't inadvertently cancel a homing sequence
    if (!isHoming()) {
      state = State.ClosedLoop;
    }
  }

  /**
   * Sets the height setpoint for the elevator
   *
   * @return The current height of the elevator
   */
  public Distance getHeight() {
    return elevatorInputs.position;
  }

  public Command goToCommand(Distance dist) {
    return runOnce(() -> setHeight(dist))
        .andThen(Commands.idle(this).until(() -> state == State.Stopped))
        .withName("GoToElevator");
  }

  public Command advanceByCommand(Distance dist) {
    return defer(() -> goToCommand(getHeight().plus(dist))).withName("AdvanceByElevator");
  }

  public Command advanceWhileCommand(Distance dist) {
    return run(() -> setHeight(getHeight().plus(dist))).withName("AdvanceWhileElevator");
  }

  private void setOpenLoop(Voltage voltage) {
    if (!isHoming()) {
      assembly.clearSetpoint();
    }
    elevatorIO.setOpenLoop(voltage);

    if (isHoming()) {
      return;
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

  /** Stop the motor from moving */
  public void stop() {
    setOpenLoop(Volts.zero());
  }

  /** Start homing the elevator */
  public void home() {
    state = State.HomingDown;
    needRehomeAlert.set(false);
    badHomeAlert.set(false);
  }

  public boolean isHoming() {
    return state == State.HomingDown || state == State.HomingUp;
  }

  /**
   * Creates a command that stops the motor from moving
   *
   * <p>The command simply calls {@link #stop()} and ends immediately
   *
   * @return A command that calls {@link #stop()}
   */
  public Command stopCommand() {
    return runOnce(this::stop).withName("StopElevator");
  }

  /**
   * Creates a command that homes the elevator
   *
   * <p>The command simply calls {@link #home()} and ends immediately
   *
   * @return A command that calls {@link #home()}
   */
  public Command homeCommand() {
    return runOnce(this::home).withName("HomeElevator");
  }

  /**
   * Creates a command that homes the elevator and waits until it stops
   *
   * <p>The command calls {@link #home()} and waits until the elevator hits home
   *
   * @return A command that calls {@link #home()}
   */
  public Command homeBlockingCommand() {
    return runOnce(this::home)
        .andThen(Commands.waitUntil(() -> state == State.Stopped))
        .withName("HomeBlockingElevator");
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(this::stop)
        .withTimeout(0.5)
        .andThen(sysId.quasistatic(direction))
        .beforeStarting(
            () -> {
              if (elevatorIO instanceof ElevatorIOTalonFX falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (elevatorIO instanceof ElevatorIOTalonFX falcon) {
                falcon.disableOpenLoopSoftwareLimitSwitches();
              }
            });
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(this::stop)
        .withTimeout(0.5)
        .andThen(sysId.dynamic(direction).withTimeout(1))
        .beforeStarting(
            () -> {
              if (elevatorIO instanceof ElevatorIOTalonFX falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (elevatorIO instanceof ElevatorIOTalonFX falcon) {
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
