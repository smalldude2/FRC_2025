package frc.robot.subsystems.intake.end_effector;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class EndEffectorIOSim extends SubsystemBase implements EndEffectorIO {
  private final SingleJointedArmSim armSim =
      new SingleJointedArmSim(
          LinearSystemId.identifyPositionSystem(EndEffectorConstants.kV, EndEffectorConstants.kA),
          EndEffectorConstants.endEffectorMotorGearBox,
          EndEffectorConstants.gearRatio,
          EndEffectorConstants.endEffectorLength.in(Meters),
          EndEffectorConstants.bottomLimit.in(Radians),
          EndEffectorConstants.topLimit.in(Radians),
          // Simulate gravity
          false,
          // Starting position
          Degrees.of(90).in(Radians),
          // Position Noise
          0.0,
          // Velocity Noise
          0.0);
  private final ProfiledPIDController pidController =
      new ProfiledPIDController(
          EndEffectorConstants.kP,
          EndEffectorConstants.kI,
          EndEffectorConstants.kD,
          new Constraints(
              EndEffectorConstants.velocityLimit.in(RadiansPerSecond),
              EndEffectorConstants.accelerationLimit.in(RadiansPerSecondPerSecond)));
  private final ArmFeedforward feedforward =
      new ArmFeedforward(
          // EndEffectorConstants.kS,
          0.0, EndEffectorConstants.kG, EndEffectorConstants.kV, EndEffectorConstants.kA);

  private enum SetpointType {
    Position,
    Voltage,
    None
  }

  private SetpointType setpointType = SetpointType.None;
  private double setpoint = 0.0;
  private double positionOffset = 0.0;

  @Override
  public void updateInputs(EndEffectorIOInputs inputs) {
    double voltage = armSim.getInput(0);
    double supplyCurrent = armSim.getCurrentDrawAmps();

    inputs.connected = true;
    inputs.position = Radians.of(armSim.getAngleRads() - positionOffset);
    inputs.velocity = RadiansPerSecond.of(armSim.getVelocityRadPerSec());
    inputs.appliedVolts = Volts.of(voltage);
    inputs.currentSupplyAmps = Amps.of(supplyCurrent);
    inputs.currentStatorAmps = Amps.zero();
  }

  @Override
  public void setAngle(Angle angle) {
    setpointType = SetpointType.Position;
    setpoint = angle.in(Radians);
    pidController.reset(armSim.getAngleRads(), armSim.getVelocityRadPerSec());
  }

  @Override
  public void setOpenLoop(Voltage output) {
    setpointType = SetpointType.Voltage;
    setpoint = output.in(Volts);
  }

  @Override
  public void setHome() {
    positionOffset = armSim.getAngleRads();
  }

  @Override
  public void simulationPeriodic() {
    double voltage =
        switch (setpointType) {
          case Position -> {
            double pidOutput = pidController.calculate(armSim.getAngleRads(), setpoint);
            double feedforwardOutput =
                feedforward.calculate(armSim.getAngleRads(), pidController.getSetpoint().velocity);
            yield pidOutput + feedforwardOutput;
          }
          case Voltage -> setpoint;
          case None -> 0.0;
        };

    armSim.setInputVoltage(voltage);
    armSim.update(0.02);
  }
}
