package frc.robot.subsystems.endEffector.arm;

import static frc.robot.util.Log.logf;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.platforms.PlatformBase;
import frc.robot.subsystems.motors.MotorKraken;
import frc.robot.util.SubsystemDM;
import java.util.function.DoubleSupplier;

public class EndEffectorArm extends SubsystemDM {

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
    effectorTiltMotor.setMotionMagicParameters(100, 70);
    // effectorTiltMotor.setBrakeMode(true);
    effectorTiltMotor.setMotorPID(
        EndEffectorArmConstants.tiltP,
        EndEffectorArmConstants.tiltI,
        EndEffectorArmConstants.tiltD,
        EndEffectorArmConstants.tiltV);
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
    if (degrees == 0.0) {
      effectorTiltMotor.setPositionMotionMagic(0);
      return true;
    } else {
      // TODO: Add logic to change reverse or not revers ased on current motor position
      double reverseDegrees = 360.0 - degrees;
      double position = -(reverseDegrees / 360.0) * EndEffectorArmConstants.tiltGearRatio;
      logf("TargetPosition %.2f", position);
      effectorTiltMotor.setPositionMotionMagic(position);
      lastTargetPosition = position;
      return true;
    }
  }

  public boolean MoveToPositionReverse(double degrees) {

    // double reverseOffset = (180 - degrees) * 2;

    if (!nearTarget()) {
      state = State.Moving;
    }
    // double finalDegrees = degrees + reverseOffset;
    double position = (degrees / 360.0) * EndEffectorArmConstants.tiltGearRatio;
    logf("ReverseTargetPosition %.2f", position);
    effectorTiltMotor.setPositionMotionMagic(position);
    lastTargetPosition = position;
    return true;
  }

  public boolean AdjustPosition(double degrees) {

    // double reverseOffset = (180 - degrees) * 2;

    if (!nearTarget()) {
      state = State.Moving;
    }
    // double finalDegrees = degrees + reverseOffset;
    // double position = (degrees / 360.0) * EndEffectorArmConstants.tiltGearRatio;
    double position =
        effectorTiltMotor.getPosition()
            + ((degrees / 360.0) * EndEffectorArmConstants.tiltGearRatio);
    logf("ReverseTargetPosition %.2f", position);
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

  public boolean nearTarget() {
    return Math.abs(effectorTiltMotor.getPosition() - lastTargetPosition)
        < EndEffectorArmConstants.movementTolerance;
  }

  @Override
  public void periodic() {
    if (PlatformBase.count % 20 == 5) {
      SmartDashboard.putNumber("EffTilt", getEndEffectorAngle());
      SmartDashboard.putNumber("EffTiltTar", getEndEffectorTarget());
      SmartDashboard.putString("EffState", state.toString());
      if (state != State.Idle) {
        logf(
            "Get position %.2f, Last target position %.2f\n",
            effectorTiltMotor.getPosition(), lastTargetPosition);
      }
    }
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

  public Command MoveClockwise(double degrees) {
    return runOnce(() -> AdjustPosition(degrees)).until(() -> state == State.Idle);
  }

  public Command MoveCounterClockwise(double degrees) {
    return runOnce(() -> AdjustPosition(-degrees)).until(() -> state == State.Idle);
  }

  public Command MarkHomeEndEffectorCommand() {
    return runOnce(() -> markHomeCoralEffector());
  }

  public class MoveArm extends Command {
    double degrees;
    boolean directionForward;

    public MoveArm(double degrees, boolean directionForward) {
      // Use addRequirements() here to declare subsystem dependencies.
      this.degrees = degrees;
      this.directionForward = directionForward;
    }

    // Called when the command is initially scheduled.
    @Override
    public void initialize() {
      if (directionForward) {
        MoveToPositionCommand(degrees);
      } else {
        MoveToPositionCommandReverse(degrees);
      }
    }

    // Called every time the scheduler runs while the command is scheduled.
    @Override
    public void execute() {}

    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
      logf("Move ARM ended target:%.2d actual:%.2f", degrees, getEndEffectorAngle());
    }

    @Override
    public boolean isFinished() {
      return state == State.Idle;
    }
  }

  public boolean isNearHome() {
    // Check if the tilt motor is near the home position
    return Math.abs(effectorTiltMotor.getPosition()) < EndEffectorArmConstants.homeTolerance;
  }
}
