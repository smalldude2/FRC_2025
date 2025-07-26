package frc.robot.subsystems.coralEffector;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorSparkMax;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;

public class CoralEffector extends SubsystemDM {
  // This class should contain methods and properties specific to the Coral
  // Effector subsystem
  private MotorSparkMax effectorIntakeMotor =
      new MotorSparkMax("coralEffectorMotor", 37, -1, null, false, true);
  // private MotorKraken effectorTiltMotor = new MotorKraken("elevatorMotor", 32,
  // -1, true);
  DigitalInput limitSwitch = new DigitalInput(1);
  private static final double intake_speed = 0.5; // Default intake speed (0 to 1)
  private static final double holding_speed = -0.4; // Default intake speed (0 to 1)
  private static final int current_limit = 30; // Current limit in amps (e.g., 40A)
  private static final int max_current = 40; // Current limit in amps (e.g., 40A)
  private State state = State.Idle; // Initial state is Idle
  private int settingDuration = 250;
  private int homingDuration = 250; // Duration for homing in 20ms increments

  private enum State {
    Intaking,
    Idle,
    Reverse,
    Reversed,
    Homing,
    Homed,
    FailedHome
  }

  public CoralEffector() {
    // Constructor for the Coral Effector subsystem
    effectorIntakeMotor.setBrakeMode(true); // Set brake mode for the intake motor
    effectorIntakeMotor.setCurrentLimit(max_current);
  }

  public void startIntaking() {
    // Method to start the intake process
    state = State.Intaking; // Change state to Intaking
    effectorIntakeMotor.setSpeed(-intake_speed); // Set motor speed for intake
  }

  public void stopMoving() {
    state = State.Idle;
    effectorIntakeMotor.setSpeed(0);
  }

  public void startReversing() {
    state = State.Reverse;
    effectorIntakeMotor.setSpeed(intake_speed);
  }

  public void MoveToPosition(double position) {

    // effectorTiltMotor.setPositionMotionMagic(position);
    // if (Math.abs(effectorTiltMotor.getPosition()) >= position) {
    Log.logf("Reached target position: %.3f\n", position);
    settingDuration = 250; // Reset setting duration to 250 (5 seconds at 20ms intervals)
    // }
    settingDuration--; // Decrement duration
    if (settingDuration < 0) {
      Log.logf("Could not move to position \n");
      // state = State.FailPosition; Update state to FailedHome
      // elevatorMotor.setSpeed(0); Stop the motor
      return;
    }
  }

  @Override
  public void periodic() {
    // Implement periodic updates for the Coral Effector subsystem
    // This method is called periodically by the robot code
    SmartDashboard.putNumber("Eff Current", effectorIntakeMotor.getMotorCurrent());
    if (state == State.Intaking) {
      if (effectorIntakeMotor.getMotorCurrent() >= current_limit) {
        effectorIntakeMotor.setSpeed(holding_speed); // Stopintake if current exceeds limit.
        state = State.Idle; // Change state to Idle
        return;
      }
    } else if (state == State.Idle) {
      return;
    } else if (state == State.Reverse) {
      return;
    } else if (state == State.Reversed) {
      return;
    } else if (state == State.Homing) {
      if (!limitSwitch.get()) {
        Log.logf("hit limit switch\n");
        // effectorTiltMotor.setSpeed(0); // Stop the motor
        state = State.Homed; // Update state to Homed
        // effectorTiltMotor.setPosition(0); // Reset position to 0
        return;
      }
      homingDuration--; // Decrement duration
      Log.logf("Time for the homing sequence %d/n", homingDuration);
      if (homingDuration < 0) {
        Log.logf("Homing sibling elevator failed \n");
        state = State.FailedHome; // Update state to FailedHome
        // effectorTiltMotor.setSpeed(0); // Stop the motor
        return;
      }
    } else if (state == State.Homed) {
      // check if homed
      if (!limitSwitch.get()) {
        // if (effectorTiltMotor.getVelocity() < 0) {
        // Log.logf("Homed but moving down \n");
        // effectorTiltMotor.setSpeed(0); // Stop the motor
        // effectorTiltMotor.setPosition(0); // Reset position to 0
        // }
      }
      return;
    } else if (state == State.FailedHome) {
      return;
    }
  }

  public Command intakeCommand() {
    return run(() -> startIntaking());
  }

  public Command moveToCommand(double position) {
    return run(() -> MoveToPosition(position));
  }

  public Command stopMovingCommand() {
    return run(() -> stopMoving());
  }

  public Command reverseCommand() {
    return startEnd(this::startReversing, this::stopMoving).withTimeout(5);
  }
}
