package frc.robot.subsystems.groundIntake;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.util.SubsystemDM;

// import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
// import com.revrobotics.spark.ClosedLoopSlot;
// import com.revrobotics.spark.SparkBase;
// import com.revrobotics.spark.SparkFlex;
// import com.revrobotics.spark.SparkLimitSwitch;
// import edu.wpi.first.wpilibj.motorcontrol.Spark;

public class GroundIntake extends SubsystemDM {

  DigitalInput limitSwitch = new DigitalInput(0);

  public IntakeMotor driveIntakeMotor;
  public IntakeMotor tiltIntakeMotor;

  class IntakeMotor {
    private final SparkMax motor;
    private RelativeEncoder encoder;

    public IntakeMotor(int canId, boolean inverted) {
      motor = new SparkMax(canId, MotorType.kBrushless);
      SparkMaxConfig motorConfig = new SparkMaxConfig();
      motorConfig.inverted(inverted);

      // motor.setInverted(inverted);
      motorConfig.idleMode(IdleMode.kBrake);

      encoder = motor.getEncoder();
    }

    public void setVoltage(double voltage) {
      motor.setVoltage(voltage);
    }

    public double getPosition() {
      return encoder.getPosition();
    }

    public double getVelocity() {
      return encoder.getVelocity();
    }

    public double getMotorCurrent() {
      return motor.getOutputCurrent();
    }
  }

  public GroundIntake() {
    driveIntakeMotor =
        new IntakeMotor(
            GroundIntakeConstants.driveMotorCanId,
            GroundIntakeConstants.driveMotorInverted);
    tiltIntakeMotor =
        new IntakeMotor(
            GroundIntakeConstants.tiltMotorCanId,
            GroundIntakeConstants.tiltMotorInverted);
  }

  // -------------------------------------------------------------------------------------

  MotorSparkMax tiltMotor = new MotorSparkMax(getName(), 21, 0, null, true, false);
  MotorSparkMax driveMotor = new MotorSparkMax(getName(), 22, 0, null, true, false);

  private enum State {
    Homing,
    Homed,
    FailedHome,
    Extending,
    Extended,
    FailedExtend,
    Intaking,
    CoralIntaked,
    FailedIntake,
    Idle
  }

  private int homingDuration = 150;
  private int extendingDuration = 200;
  private int intakingDuration = 200;

  public State state = State.Idle;

  @Override
  public void periodic() {
    SmartDashboard.putString("Inst", state.toString());
    SmartDashboard.putNumber("Inenc", tiltMotor.getPos());
    if (state == State.Homing) {
      homingDuration--;

      if (!limitSwitch.get()) {
        tiltMotor.setSpeed(0);
        state = State.Homed;

      } else if (homingDuration < 0) {
        System.out.println("Failed to Home");
        state = State.FailedHome;
        tiltMotor.setSpeed(0); // Stop the motor
      }

    } else if (state == State.Homed) {

    } else if (state == State.FailedHome) {

    } else if (state == State.Extending) {
      if (tiltMotor.getPos() > 15) {
        tiltMotor.setSpeed(0);
        state = State.Extended;
      }

    } else if (state == State.Extended) {

    } else if (state == State.FailedExtend) {

    } else if (state == State.Intaking) {

      if (intakingDuration > 0) {
        driveMotor.setSpeed(-0.5);
        intakingDuration--;
      } else {
        driveMotor.setSpeed(0);
        state = State.FailedIntake;
      }

      // TO DO: Add isFinished command & state

    } else if (state == State.CoralIntaked) {

    } else if (state == State.Idle) {

    }
  }

  public void HomeGroundIntake() {
    homingDuration = 150;
    state = State.Homing;
    tiltMotor.setSpeed(0.3);
  }

  public void Extend() {
    tiltMotor.setEncoderPosition(0);
    tiltMotor.setPos(15);
    tiltMotor.setBrakeMode(true);
    state = State.Extending;
  }

  public void IntakeCoralfromGround() {
    state = State.Intaking;
    intakingDuration = 200; // Reset the duration for intaking
  }

  public Command IntakeCoral() {
    return run(() -> IntakeCoralfromGround());
  }

  public Command HomeIntake() {
    return run(() -> HomeGroundIntake());
  }

  public Command ExtendIntake() {
    return run(() -> Extend());
  }
}
