package frc.robot.subsystems.groundIntake;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorSparkMax;
import frc.robot.util.SubsystemDM;

public class GroundIntakeNew extends SubsystemDM {
  // Removed invalid SparkBase instantiation
  // public SparkBase sparkbase;

  DigitalInput limitSwitch = new DigitalInput(2);
  // IndexerPresenceSensor presenceSensor = new IndexerPresenceSensor();

  MotorSparkMax tiltMotor =
      new MotorSparkMax(
          getName(),
          GroundIntakeConstants.tiltMotorCanId,
          0,
          null,
          true,
          GroundIntakeConstants.tiltMotorInverted);
  MotorSparkMax driveMotor =
      new MotorSparkMax(
          getName(),
          GroundIntakeConstants.driveMotorCanId,
          0,
          null,
          true,
          GroundIntakeConstants.driveMotorInverted);

  // MotorSparkMax indexMotor =
  //     new MotorSparkMax(
  //         null,
  //         IndexerConstants.IndexMotorCanId,
  //         0,
  //         null,
  //         false,
  //         IndexerConstants.IndexMotorInverted);

  // Drive Motor Methods
  public void intake() {
    driveMotor.setSpeed(GroundIntakeConstants.IntakePower);
    // indexMotor.setSpeed(IndexerConstants.IndexPower);
    driveMotor.setBrakeMode(true);
    // indexMotor.setBrakeMode(true);
  }

  public void stopIntake() {
    driveMotor.setSpeed(0);
    // indexMotor.setSpeed(0);
  }

  public void eject() {
    driveMotor.setSpeed(GroundIntakeConstants.EjectPower);
  }

  // Tilt Motor Methods
  public void tiltForward() {
    tiltMotor.setPos(7.5);
  }

  public void tiltBack() {
    tiltMotor.setSpeed(GroundIntakeConstants.tiltBack);
  }

  public void stopTilt() {
    tiltMotor.setSpeed(0);
  }

  public void goToZero() {
    tiltMotor.setPos(0);
  }

  private enum State {
    HOMING,
    HOMED,
    FAILED_HOME,
    EXTENDING,
    EXTENDED,
    RETRACTING,
    RETRACTED,
    FAILED_EXTEND,
    IDLE
  }

  private int homingDuration = 150;
  private int extendingDuration = 200;

  public State state = State.IDLE;

  @Override
  public void periodic() {
    SmartDashboard.putString("Inst", state.toString());
    SmartDashboard.putNumber("Inenc", tiltMotor.getPos());

    if (state == State.HOMING) {
      // Maybe presence sensor check here? Assuming we don't want to home with a coral
      tiltBack();
      homingDuration--;

      if (!limitSwitch.get()) {
        stopTilt();
        state = State.HOMED;

      } else if (homingDuration < 0) {
        stopTilt();
        state = State.FAILED_HOME;
      }

    } else if (state == State.HOMED) {
      tiltMotor.setEncoderPosition(0);
      state = State.IDLE;

    } else if (state == State.FAILED_HOME) {
      System.out.println("Failed to Home. Try again.");
      stopTilt();

    } else if (state == State.EXTENDING) {
      extendingDuration--;
      tiltForward();

      if (tiltMotor.getPos() > 7.5) {
        stopTilt();
        state = State.EXTENDED;

      } else if (extendingDuration < 0) {
        stopTilt();
        state = State.FAILED_EXTEND;
      }

    } else if (state == State.EXTENDED) {
      state = State.IDLE;
      // state = State.INTAKING
      // In the future, we can transition to the intake state from here

    } else if (state == State.RETRACTING) {
      goToZero();

      if (tiltMotor.getPos() < 0.05) {
        state = State.RETRACTED;

      } else {
        state = State.RETRACTING;
      }

    } else if (state == State.RETRACTED) {
      tiltMotor.setEncoderPosition(0);
      state = State.IDLE;

    } else if (state == State.IDLE) {
      // stopIntake();
      // stopTilt();
    }
  }

  // TODO: Add isFinished command logic

  public void HomeGroundIntake() {
    homingDuration = 150;
    state = State.HOMING;
  }

  public void Extend() {
    // if (state == State.EXTENDED) {
    //   return;
    // } else {
    //   tiltMotor.setEncoderPosition(0);
    // }

    tiltMotor.setBrakeMode(true);
    extendingDuration = 200;
    state = State.EXTENDING;
  }

  public void zeroIntake() {
    state = State.RETRACTING;
  }

  public Command IntakeCoralCommand() {
    return startEnd(this::intake, this::stopIntake).withTimeout(4);
    // return new SequentialCommandGroup(
    //     run(() -> intake()), new WaitCommand(4), run(() -> stopIntake()));
  }

  public Command HomeIntakeCommand() {
    return run(() -> HomeGroundIntake());
  }

  public Command ExtendIntakeCommand() {
    return run(() -> Extend());
  }

  public Command GoToZero() {
    return run(() -> zeroIntake());
  }
}
