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

public class EndEffector extends SubsystemDM {
  private final EndEffectorIO endEffectorIO;
  private final EndEffectorIOInputsAutoLogged endEffectorInputs =
      new EndEffectorIOInputsAutoLogged();
  private final SysIdRoutine sysId;

  private int currentLimitCycles = 0;

  public EndEffector(EndEffectorIO endEffectorIO) {
    this.endEffectorIO = endEffectorIO;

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
    endEffectorIO.updateInputs(endEffectorInputs);
    Logger.processInputs("EndEffector", endEffectorInputs);

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      stop();

      // ---- No other code in periodic below this runs while disabled ----
      return;
    }

    if (endEffectorInputs.connected) {
      double currentLimit = EndEffectorConstants.maxCurrentSoft;
      if (endEffectorInputs.currentSupplyAmps > currentLimit) {
        currentLimitCycles += 1;
      } else {
        currentLimitCycles = 0;
      }
      boolean currentLimitHit = currentLimitCycles > EndEffectorConstants.currentLimitMaxCycles;

      if (currentLimitHit) {
        Log.log("End Effector hit current limit");
      }
      Logger.recordOutput("EndEffector/CurrentLimitHit", currentLimitHit);
    } else {
      currentLimitCycles = 0;
    }
  }

  public void setAngle(Angle angle) {
    double rad = MathUtil.angleModulus(angle.in(Units.Radians));

    rad =
        MathUtil.clamp(
            rad,
            EndEffectorConstants.bottomLimit.in(Units.Radians),
            EndEffectorConstants.topLimit.in(Units.Radians));

    Logger.recordOutput(
        "EndEffector/LastSetpoint", Angle.ofRelativeUnits(rad, Units.Radians).in(Units.Degrees));
    endEffectorIO.setAngle(Units.Radians.of(rad));
  }

  public Angle getAngle() {
    return endEffectorInputs.position;
  }

  public void stop() {
    endEffectorIO.setOpenLoop(Units.Volts.zero());
  }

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
