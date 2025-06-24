package frc.robot.subsystems.climber;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;

public class ClimberIOSim implements ClimberIO {
  @Override
  public void updateInputs(ClimberIOInputs inputs) {
    throw new UnsupportedOperationException("Unimplemented method 'updateInputs'");
  }

  @Override
  public void setOpenLoop(Voltage output) {
    throw new UnsupportedOperationException("Unimplemented method 'setOpenLoop'");
  }

  @Override
  public void setRatchet(RatchetState state) {
    throw new UnsupportedOperationException("Unimplemented method 'setRatchet'");
  }

  @Override
  public void goToPosition(Angle pos) {
    throw new UnsupportedOperationException("Unimplemented method 'goToPosition'");
  }

  @Override
  public void setHome() {
    throw new UnsupportedOperationException("Unimplemented method 'setHome'");
  }
}
