package frc.robot.subsystems.siblingClimber;

import static frc.robot.util.Log.logf;

import com.ctre.phoenix6.hardware.CANcoder;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.motors.MotorFlex;
import frc.robot.subsystems.motors.MotorSparkMax;
// import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;

public class SiblingClimber extends SubsystemDM {

  MotorSparkMax intakeMotor =
      new MotorSparkMax(
          getName(), SiblingClimberConstants.INTAKE_MOTOR_CANID, 0, null, true, false);
  MotorFlex tiltMotor =
      new MotorFlex("tiltMotor", SiblingClimberConstants.TILT_MOTOR_CANID, -1, null, false);
  CANcoder tiltEncoder = new CANcoder(50);

  public double encoderPosition = tiltEncoder.getAbsolutePosition().getValueAsDouble();
  public double targetPos = 0.0;
  ClimberPresenceSensor presenceSensor = new ClimberPresenceSensor();

  private boolean direction = true; // true == etending false = retracting
  private int count = 0;
  private boolean ratchetLocked = false;
  private final Servo servo = new Servo(8);
  private double servoAngle = 135;

  private enum LATCH {
    LOCKED,
    UNLOCKED
  };

  public SiblingClimber() {
    tiltMotor.setMaxMotionPositionParameters(50, 600, .1);
    setLatch(LATCH.LOCKED);
  }

  public enum State {
    EXTENDING,
    RETRACTING,
    INTAKING,
    IDLE
  }

  public State state = State.IDLE;

  public void periodic() {
    // presenceSensor.updateInputs();
    count++;
    encoderPosition = tiltEncoder.getAbsolutePosition().getValueAsDouble();
    if (count % 20 == 0) {
      SmartDashboard.putNumber("Clm Encoder", encoderPosition);
      SmartDashboard.putBoolean("Clm Dir", direction);
      SmartDashboard.putNumber("Clm Motor", tiltMotor.getPos());
      SmartDashboard.putString("Clm State", state.toString());
      SmartDashboard.putBoolean("Clm Lock", ratchetLocked);

      if (state != State.IDLE) {
        logf(
            "DIR:%b enc:%.2f req:%.2f state:%s lock:%b",
            direction, encoderPosition, targetPos, state.toString(), ratchetLocked);
      }
    }
    if ((direction && (encoderPosition >= targetPos))
        || (!direction && (encoderPosition <= targetPos))) {
      tiltMotor.setSpeed(0);
      if (state == State.EXTENDING) {
        setLatch(LATCH.LOCKED);
      }
      state = State.IDLE;
    }
  }

  public void intakeClimber() {
    intakeMotor.setSpeed(SiblingClimberConstants.INTAKE_POWER);
  }

  public void extendClimber() {
    tiltMotor.setSpeed(SiblingClimberConstants.TILT_FORWARD);
  }

  public void retractClimber() {
    tiltMotor.setSpeed(SiblingClimberConstants.TILT_BACK);
  }

  public void stopClimberIntake() {
    intakeMotor.setSpeed(0);
  }

  public double getAbsoluteEncoderPosition() {
    return tiltEncoder.getAbsolutePosition().getValueAsDouble();
  }

  // public Command ExtendClimberCommandBad(double inputEncoderTargetPos) {
  //   targetPos = inputEncoderTargetPos;
  //   direction = true;
  //   state = State.EXTENDING;
  //   logf("***extend");
  //   // return run(() -> extendClimber()).until(() -> true);
  //   return run(() -> extendClimber()).until(() -> state == State.IDLE);
  // }

  public Command Retract(double inputEncoderTargetPos) {
    return new InstantCommand(
        new Runnable() {
          public void run() {
            targetPos = inputEncoderTargetPos;
            direction = false;
            state = State.RETRACTING;
            logf("***retract");
            retractClimber();
            setLatch(LATCH.LOCKED);
          }
        });
  }

  public Command SetUnLock() {
    return new InstantCommand(
        new Runnable() {
          public void run() {
            logf("***Unlock Climber");
            setLatch(LATCH.UNLOCKED);
          }
        });
  }

  public Command Extend(double inputEncoderTargetPos) {
    return new InstantCommand(
        new Runnable() {
          public void run() {
            targetPos = inputEncoderTargetPos;
            direction = true;
            state = State.EXTENDING;
            logf("***extend");
            extendClimber();
            setLatch(LATCH.UNLOCKED);
          }
        });
  }

  public Command ActivateIntake() {
    return startEnd(this::intakeClimber, this::stopClimberIntake).withTimeout(1);
  }

  public Command RetractClimberCommandBad(double inputEncoderTargetPos) {
    targetPos = inputEncoderTargetPos;
    direction = false;
    state = State.RETRACTING;
    System.out.println("***retract");
    // return run(() -> retractClimber()).until(() -> true);
    return run(() -> retractClimber()).until(() -> state == State.IDLE);
  }

  public Command IntakeClimberCommandBad() {
    state = State.INTAKING;
    // return run(() -> intakeClimber()).until(() -> state == State.IDLE);
    // return startEnd(this::intakeClimber, this::stopClimberIntake).until(() -> state ==
    // State.IDLE);
    return new InstantCommand(
        new Runnable() {
          public void run() {
            logf("intake on");
            intakeClimber();
          }
        });
    //     .andThen(new WaitCommand(5))
    //     .andThen(
    //         new InstantCommand(
    //             new Runnable() {
    //               public void run() {
    //                 logf("stop intake");
    //                 stopClimberIntake();
    //               }
    //             }));
    // };
  }

  public Command stopClimberCommand() {
    return new InstantCommand(
        new Runnable() {
          public void run() {
            logf("stop Intake");
            stopClimberIntake();
          }
        });
  }

  private void setLatch(LATCH latch) {
    int mSeconds = 0;
    switch (latch) {
      case LOCKED:
        servoAngle = 120;
        mSeconds = 1300;
        ratchetLocked = true;
        break;
      case UNLOCKED:
        servoAngle = 150;
        mSeconds = 1700;
        ratchetLocked = false;
        break;
    }
    logf("Latch %s angle:%.0f", latch, servoAngle);
    try {
      // servo.setAngle(servoAngle);
      servo.setPulseTimeMicroseconds(mSeconds);
    } catch (Exception e) {
      logf("Unable to set servo angle", e.toString());
    }
  }
}
