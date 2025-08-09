package frc.robot.subsystems.endEffector.arm;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorKraken;
import frc.robot.util.SubsystemDM;
import java.util.function.DoubleSupplier;

public class EndEffectorArm extends SubsystemDM {
  private final DoubleSupplier elevatorPosition;

  private MotorKraken effectorTiltMotor =
      new MotorKraken(
          "endEffectorTiltMotor", EndEffectorArmConstants.effectorTiltMotorCanId, -1, true);

  // private DigitalInput limitSwitch = new DigitalInput(EndEffectorArmConstants.limitSwitchPort);

  private enum State {
    Idle,
    Moving,
  }

  private State state = State.Idle;
  private double lastTargetPosition = 0.0;

  public EndEffectorArm(DoubleSupplier elevatorPosition) {
    effectorTiltMotor.setMotionMagicParameters(50, 100);
    effectorTiltMotor.setBrakeMode(true);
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
    effectorTiltMotor.setPosition(0);
    effectorTiltMotor.setPositionMotionMagic(0);
    lastTargetPosition = 0.0;
    state = State.Idle;
  }

  public boolean MoveToPosition(double degrees) {
    double position = (degrees / 360.0) * EndEffectorArmConstants.tiltGearRatio;

    if (elevatorPosition.getAsDouble() < 12) {
      return false;
    }

    effectorTiltMotor.setPositionMotionMagic(position);
    lastTargetPosition = position;
    state = State.Moving;

    return true;
  }

  @Override
  public void periodic() {
    // TODO: Use advantage kit
    SmartDashboard.putNumber("EffTilt", effectorTiltMotor.getPosition());
    SmartDashboard.putNumber("EffTiltTar", lastTargetPosition);

    if (Math.abs(effectorTiltMotor.getPosition() - lastTargetPosition) < 0.2) {
      state = State.Idle;
    }
  }

  public Command MoveToPositionCommand(double degrees) {
    return run(() -> MoveToPosition(degrees)).until(() -> state == State.Idle);
  }

  public Command MarkHomeEndEffectorCommand() {
    return runOnce(() -> markHomeCoralEffector());
  }

  public boolean isNearHome() {
    // Check if the tilt motor is near the home position
    return Math.abs(effectorTiltMotor.getPosition()) < EndEffectorArmConstants.homeTolerance;
  }
}
