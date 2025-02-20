package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ElevatorIOSim extends SubsystemBase implements ElevatorIO {
  private final ElevatorSim elevatorSim =
      new ElevatorSim(
          ElevatorConstants.kV,
          ElevatorConstants.kA,
          ElevatorConstants.elevatorMotorGearBox,
          ElevatorConstants.bottomLimit.in(Meters),
          ElevatorConstants.topLimit.in(Meters),
          // Simulate gravity
          false,
          // Starting position
          0.4,
          // Position Noise
          0.0,
          // Velocity Noise
          0.0);
  private final ProfiledPIDController pidController =
      new ProfiledPIDController(
          ElevatorConstants.kP,
          ElevatorConstants.kI,
          ElevatorConstants.kD,
          new Constraints(
              ElevatorConstants.velocityLimit.in(MetersPerSecond),
              ElevatorConstants.accelerationLimit.in(MetersPerSecondPerSecond)));
  private final ElevatorFeedforward feedforward =
      new ElevatorFeedforward(
          ElevatorConstants.kS, ElevatorConstants.kG, ElevatorConstants.kV, ElevatorConstants.kA);

  private enum SetpointType {
    Position,
    Voltage,
    None
  }

  private SetpointType setpointType = SetpointType.None;
  private double setpoint = 0.0;

  // Offset for homing
  private double positionOffset = 0.0;

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    double voltage = elevatorSim.getInput(0);
    double supplyCurrent = elevatorSim.getCurrentDrawAmps();

    inputs.connected = true;
    inputs.position = Meters.of(elevatorSim.getPositionMeters() - positionOffset);
    inputs.velocity = MetersPerSecond.of(elevatorSim.getVelocityMetersPerSecond());
    inputs.appliedVolts = Volts.of(voltage);
    inputs.currentSupplyAmps = Amps.of(supplyCurrent);
    inputs.currentStatorAmps = Amps.zero();

    inputs.forwardLimitSwitch = elevatorSim.hasHitUpperLimit();
    inputs.reverseLimitSwitch = elevatorSim.hasHitLowerLimit();
  }

  @Override
  public void setHeight(Distance dist) {
    setpointType = SetpointType.Position;
    setpoint = dist.in(Meters);
    pidController.reset(elevatorSim.getPositionMeters(), elevatorSim.getVelocityMetersPerSecond());
  }

  @Override
  public void setOpenLoop(Voltage output) {
    setpointType = SetpointType.Voltage;
    setpoint = output.in(Volts);
  }

  @Override
  public void setHome() {
    positionOffset = elevatorSim.getPositionMeters();
  }

  @Override
  public void simulationPeriodic() {
    double voltage =
        switch (setpointType) {
          case Position -> {
            double pidOutput = pidController.calculate(elevatorSim.getPositionMeters(), setpoint);
            double feedforwardOutput = feedforward.calculate(pidController.getSetpoint().velocity);
            yield pidOutput + feedforwardOutput;
          }
          case Voltage -> setpoint;
          case None -> 0.0;
        };

    // Simulate lower limit switch
    if (elevatorSim.hasHitLowerLimit() && voltage < 0.0) {
      voltage = 0;
    }

    elevatorSim.setInputVoltage(voltage);
    elevatorSim.update(0.02);
  }
}
