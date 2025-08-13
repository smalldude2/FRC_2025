package frc.robot.subsystems.endEffector.intake;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorSparkMax;
import frc.robot.util.RunningAverage;
import frc.robot.util.SubsystemDM;

public class EndEffectorIntake extends SubsystemDM {

  public boolean isCoralPresent = false;

  private final RunningAverage currentAvg = new RunningAverage(3);

  private MotorSparkMax effectorIntakeMotor =
      new MotorSparkMax(
          "coralEffectorMotor",
          EndEffectorIntakeConstants.effectorIntakeMotorCanId,
          -1,
          null,
          false,
          true);

  private State state = State.IDLE;

  // private int settingDuration = 250;
  // private int homingDuration = 250;

  public EndEffectorIntake() {
    effectorIntakeMotor.setBrakeMode(true);
    effectorIntakeMotor.setCurrentLimit(EndEffectorIntakeConstants.MAX_CURRENT_CORAL);
  }

  public void startIntakingCoral() {
    state = State.INTAKING_CORAL;
    effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.INTAKE_SPEED_CORAL);
    isCoralPresent = false;
  }

  public void startIntakingAlgae() {
    state = State.INTAKING_ALGAE;
    effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.INTAKE_SPEED_ALGAE);
  }

  public void stopMoving() {
    state = State.IDLE;
    effectorIntakeMotor.setSpeed(0);
  }

  public void startReversingCoral() {
    state = State.REVERSE_CORAL;
    effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.REVERSE_SPEED_CORAL);
  }

  public void startReversingAlgae() {
    state = State.REVERSE_CORAL;
    effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.REVERSE_SPEED_ALGAE);
  }

  private enum State {
    INTAKING_CORAL,
    INTAKING_ALGAE,
    IDLE,
    REVERSE_CORAL,
    REVERSE_ALGAE,
  }

  // public void MoveToPosition(double position) {
  // Log.logf("Reached target position: %.3f\n", position);
  // settingDuration = 250;
  // settingDuration--;
  // if (settingDuration < 0) {
  // Log.logf("Could not move to position \n");
  // return;
  // }
  // }

  @Override
  public void periodic() {
    currentAvg.addMeasurement(effectorIntakeMotor.getMotorCurrent());

    SmartDashboard.putNumber("Eff Current", effectorIntakeMotor.getMotorCurrent());
    SmartDashboard.putNumber("Avg Current", currentAvg.getAverage());

    if (state == State.INTAKING_CORAL) {
      if (currentAvg.getAverage() >= EndEffectorIntakeConstants.CURRENT_LIMIT_CORAL) {
        effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.HOLDING_SPEED_CORAL);
        state = State.IDLE;
        return;
      }
    }

    if (state == State.INTAKING_ALGAE) {

      if (currentAvg.getAverage() >= EndEffectorIntakeConstants.CURRENT_LIMIT_ALGAE) {
        effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.HOLDING_SPEED_ALGAE);
        state = State.IDLE;
        return;
      }

    } else if (state == State.REVERSE_CORAL) {
      return;

    } else if (state == State.REVERSE_ALGAE) {
      return;

    } else if (state == State.INTAKING_ALGAE) {
      if (currentAvg.getAverage() >= EndEffectorIntakeConstants.CURRENT_LIMIT_ALGAE) {
        effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.HOLDING_SPEED_ALGAE);
        state = State.IDLE;
        return;
      }

    } else if (state == State.IDLE) {
      return;
    }
  }

  public Command IntakeCommandCoral() {
    return startEnd(this::startIntakingCoral, this::stopMoving).until(() -> state == State.IDLE);
  }

  public Command IntakeAlgaeCommand() {
    return startEnd(this::startIntakingAlgae, this::stopMoving).until(() -> state == State.IDLE);
  }

  public Command stopMovingCommand() {
    return runOnce(this::stopMoving);
  }

  public Command ReverseCommandCoral() {
    return startEnd(this::startReversingCoral, this::stopMoving).withTimeout(.75);
  }

  public Command ReverseCommandAlgae() {
    return startEnd(this::startReversingAlgae, this::stopMoving).withTimeout(.75);
  }
}
