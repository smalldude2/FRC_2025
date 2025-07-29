package frc.robot.subsystems.endEffector.arm;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorKraken;
import frc.robot.util.SubsystemDM;

public class EndEffectorArm extends SubsystemDM {

  private MotorKraken effectorTiltMotor =
      new MotorKraken(
          "endEffectorTiltMotor", EndEffectorArmConstants.effectorTiltMotorCanId, -1, true);

  DigitalInput limitSwitch = new DigitalInput(EndEffectorArmConstants.limitSwitchPort);

  public EndEffectorArm() {
    effectorTiltMotor.setMotionMagicParameters(50, 100);
    effectorTiltMotor.setBrakeMode(true);
    effectorTiltMotor.setMotorPID(
        EndEffectorArmConstants.tiltP,
        EndEffectorArmConstants.tiltI,
        EndEffectorArmConstants.tiltD,
        EndEffectorArmConstants.tiltV);
  }

  public void stopTilt() {
    effectorTiltMotor.setSpeed(0); // Stop the tilt motor
  }

  public void zeroCoralEffector() {
    effectorTiltMotor.setPositionMotionMagic(0); // Reset encoder position to 0
    effectorTiltMotor.setPosition(0);
  }

  public void MoveToPosition(double degrees) {
    double position = (degrees / 360.0) * EndEffectorArmConstants.tiltGearRatio;
    effectorTiltMotor.setPositionMotionMagic(position);

    //   double upperLimit = position + 0.1;
    //   double lowerLimit = position - 0.1;

    if (Math.abs(effectorTiltMotor.getPosition()) >= position) {
      stopTilt();
    }

    //   if (effectorTiltMotor.getPosition() > upperLimit && effectorTiltMotor.getPosition() <
    // lowerLimit) {
    //     stopTilt();

    //   } else if (effectorTiltMotor.getPosition() > upperLimit) {
    //     effectorTiltMotor.setPositionMotionMagic(position);

    //   } else if (effectorTiltMotor.getPosition() < lowerLimit) {
    //     effectorTiltMotor.setPositionMotionMagic(position);
    //   }
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("EffTilt", effectorTiltMotor.getPosition());
  }

  public Command ScoreCoralCommand(double degrees) {
    return run(() -> MoveToPosition(degrees));
  }

  public Command HomeEndEffectorCommand() {
    return runOnce(() -> zeroCoralEffector());
  }
}
