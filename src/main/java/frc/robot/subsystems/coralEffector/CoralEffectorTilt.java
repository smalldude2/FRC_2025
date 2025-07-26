package frc.robot.subsystems.coralEffector;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorKraken;
import frc.robot.util.SubsystemDM;

public class CoralEffectorTilt extends SubsystemDM {
  private int tiltGearRatio = 23;

  private MotorKraken effectorTiltMotor = new MotorKraken("elevatorMotor", 31, -1, true);

  public CoralEffectorTilt() {
    effectorTiltMotor.setMotionMagicParameters(50, 100);
    effectorTiltMotor.setBrakeMode(true);
    effectorTiltMotor.setMotorPID(.5, 0, 0, .12);
  }

  public void stopTilt() {
    effectorTiltMotor.setSpeed(0); // Stop the tilt motor
  }

  public void zeroCoralEffector() {
    effectorTiltMotor.setPositionMotionMagic(0); // Reset encoder position to 0
    // effectorTiltMotor.setPosition(0);
  }

  public void MoveToPosition(double degrees) {
    double position = (degrees / 360.0) * tiltGearRatio;
    effectorTiltMotor.setPositionMotionMagic(position);

    if (Math.abs(effectorTiltMotor.getPosition()) >= position) {
      stopTilt();
    }
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("EffTilt", effectorTiltMotor.getPosition());
  }

  public Command ScoreCoralCommand(double degrees) {
    return run(() -> MoveToPosition(degrees));
  }

  public Command ZeroCoralEffector() {
    return runOnce(() -> zeroCoralEffector());
  }

  // public Command ScoreCoralCommand(double inputDegrees) {
  //    return startEnd(this::MoveToPosition(inputDegrees), this::stopTilt).withTimeout(5);
  // }

}
