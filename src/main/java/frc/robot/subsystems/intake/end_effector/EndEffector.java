package frc.robot.subsystems.intake.end_effector;

import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This subsystem handles the rotation of the end effector
 *
 * <p>In the case of real hardware, it involved the sholder motor and a can coder
 */
public class EndEffector extends SubsystemDM {
  private final EndEffectorIO endEffectorIO;
  private final EndEffectorIOInputsAutoLogged endEffectorInputs =
      new EndEffectorIOInputsAutoLogged();
  private final SysIdRoutine sysId;

  private int currentLimitCycles = 0;

  public EndEffector(EndEffectorIO endEffectorIO) {
    this.endEffectorIO = endEffectorIO;

    // Registers the sholder motor for open loop testing
    registerTestableModule(
        "End Effector", endEffectorIO, Units.Volts.of(-4.0), Units.Volts.of(4.0));

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Time.ofBaseUnits(1.0, Seconds),
                (state) -> Logger.recordOutput("EndEffector/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> endEffectorIO.setOpenLoop(voltage), null, this));
  }

  @Override
  public void periodic() {
    // Read inputs from motor
    endEffectorIO.updateInputs(endEffectorInputs);
    Logger.processInputs("EndEffector", endEffectorInputs);

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();

      // ---- No other code in periodic below this runs while disabled ----
      return;
    }

    // Handle current limiting
    if (endEffectorInputs.connected) {
      double currentLimit = EndEffectorConstants.maxCurrentSoft;
      if (endEffectorInputs.currentSupplyAmps > currentLimit) {
        currentLimitCycles += 1;
      } else {
        currentLimitCycles = 0;
      }
      boolean currentLimitHit = currentLimitCycles > EndEffectorConstants.currentLimitSoftMaxCycles;

      if (currentLimitHit) {
        // Currently we only log as the motor controller handles current limiting itself
        Log.log("End Effector hit high current");
      }
      Logger.recordOutput("EndEffector/CurrentLimitHit", currentLimitHit);
    } else {
      currentLimitCycles = 0;
    }
  }

  /**
   * Sets the target setpoint for the end effector sholder motor
   *
   * @param angle The new angle setpoint
   */
  public void setAngle(Angle angle) {
    // Get the angle in radians and normalize it
    double rad = MathUtil.angleModulus(angle.in(Units.Radians));

    // Clamp the angle to be within the legal range
    rad =
        MathUtil.clamp(
            rad,
            EndEffectorConstants.bottomLimit.in(Units.Radians),
            EndEffectorConstants.topLimit.in(Units.Radians));

    // Record the setpoint in the telemetry
    Logger.recordOutput(
        "EndEffector/LastSetpoint", Angle.ofRelativeUnits(rad, Units.Radians).in(Units.Degrees));

    // Send the new setpoint to the motor
    endEffectorIO.setAngle(Units.Radians.of(rad));
  }

  /**
   * Read the current angle of the end effector sholder motor
   *
   * @return The current angle of the end effector
   */
  public Angle getAngle() {
    return endEffectorInputs.position;
  }

  /** Stop the motor from moving */
  public void stop() {
    endEffectorIO.setOpenLoop(Units.Volts.zero());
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

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> {
          endEffectorIO.setOpenLoop(Units.Volts.zero());
        })
        .withTimeout(0.5)
        .andThen(sysId.quasistatic(direction))
        .beforeStarting(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOFalcon falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOFalcon falcon) {
                falcon.disableOpenLoopSoftwareLimitSwitches();
              }
            });
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> {
          endEffectorIO.setOpenLoop(Units.Volts.zero());
        })
        .withTimeout(0.5)
        .andThen(sysId.dynamic(direction))
        .beforeStarting(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOFalcon falcon) {
                falcon.enableOpenLoopSoftwareLimitSwitches();
              }
            })
        .finallyDo(
            () -> {
              if (endEffectorIO instanceof EndEffectorIOFalcon falcon) {
                falcon.disableOpenLoopSoftwareLimitSwitches();
              }
            });
  }

  // Set up SysId routines
  @Override
  public void exportDevelopmentAutonomous(LoggedDashboardChooser<Command> autoChooser) {
    autoChooser.addOption(
        "End Effector SysId (Quasistatic Forward)",
        sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "End Effector SysId (Quasistatic Reverse)",
        sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "End Effector SysId (Dynamic Forward)", sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "End Effector SysId (Dynamic Reverse)", sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }
}
