package frc.robot.subsystems.endEffector.arm;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorKraken;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;
import java.util.function.DoubleSupplier;

public class EndEffectorArm extends SubsystemDM {
  private final DoubleSupplier elevatorPosition;

  private MotorKraken effectorTiltMotor =
      new MotorKraken(
          "endEffectorTiltMotor", EndEffectorArmConstants.effectorTiltMotorCanId, -1, true);

  // private DigitalInput limitSwitch = new
  // DigitalInput(EndEffectorArmConstants.limitSwitchPort);

  private enum State {
    Idle,
    Moving,
    Homing
  }

  private State state = State.Idle;
  private double lastTargetPosition = 0.0;

  public EndEffectorArm(DoubleSupplier elevatorPosition) {
    effectorTiltMotor.setMotionMagicParameters(20, 20);
    // effectorTiltMotor.setBrakeMode(true);
    effectorTiltMotor.setMotorPID(
        EndEffectorArmConstants.tiltP,
        EndEffectorArmConstants.tiltI,
        EndEffectorArmConstants.tiltD,
        EndEffectorArmConstants.tiltV);

    this.elevatorPosition = elevatorPosition;

    markHomeCoralEffector();
  }

  public void stopTilt() {
    effectorTiltMotor.setSpeed(0); // Stop the tilt motor
    state = State.Idle;
  }

  public void markHomeCoralEffector() {
    // Reset encoder position to 0
    effectorTiltMotor.setEncoderPosition(0);
    effectorTiltMotor.setPositionMotionMagic(0);
    lastTargetPosition = 0.0;
    state = State.Idle;
  }

  public boolean MoveToPosition(double degrees) {

    if (!nearTarget()) {
      state = State.Moving;
    }

    double position = (degrees / 360.0) * EndEffectorArmConstants.tiltGearRatio;
    Log.logf("TargetPosition %.2f", position);
    effectorTiltMotor.setPositionMotionMagic(position);
    lastTargetPosition = position;
    return true;
  }

  public boolean MoveToPositionReverse(double degrees) {

    if (!nearTarget()) {
      state = State.Moving;
    }

    double reverseDegrees = 360.0 - degrees;
    double position = -(reverseDegrees / 360.0) * EndEffectorArmConstants.tiltGearRatio;
    Log.logf("ReverseTargetPosition %.2f", position);
    effectorTiltMotor.setPositionMotionMagic(position);
    lastTargetPosition = position;
    return true;
  }

  public double getEndEffectorAngle() {
    double angle =
        (effectorTiltMotor.getPosition() / EndEffectorArmConstants.tiltGearRatio) * 360.0;
    return angle;
  }

  public double getEndEffectorTarget() {
    double angle = (lastTargetPosition / EndEffectorArmConstants.tiltGearRatio) * 360.0;
    return angle;
  }

  private boolean nearTarget() {
    return Math.abs(effectorTiltMotor.getPosition() - lastTargetPosition)
        < EndEffectorArmConstants.movementTolerance;
  }

  @Override
  public void periodic() {
    // TODO: Use advantage kit
    SmartDashboard.putNumber("EffTilt", getEndEffectorAngle());
    SmartDashboard.putNumber("EffTiltTar", getEndEffectorTarget());
    SmartDashboard.putString("EffState", state.toString());
    // Log.logf(
    // "Get position %.2f, Last target position %.2f\n",
    // effectorTiltMotor.getPosition(), lastTargetPosition);

    if (state == State.Moving) {
      if (nearTarget()) {
        state = State.Idle;
      }
    }

    if (state == State.Homing) {
      if (isNearHome()) {
        state = State.Idle;
      }
    }
  }

  public Command MoveToPositionCommand(double degrees) {
    return run(() -> MoveToPosition(degrees)).until(() -> state == State.Idle);
  }

  public Command MoveToPositionCommandReverse(double degrees) {
    return run(() -> MoveToPositionReverse(degrees)).until(() -> state == State.Idle);
  }

  public Command MarkHomeEndEffectorCommand() {
    return runOnce(() -> markHomeCoralEffector());
  }

  public boolean isNearHome() {
    // Check if the tilt motor is near the home position
    return Math.abs(effectorTiltMotor.getPosition()) < EndEffectorArmConstants.homeTolerance;
  }
}
