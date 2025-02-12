package frc.robot.util;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public abstract class SubsystemDM extends SubsystemBase {
  public static final List<SubsystemDM> SUBSYSTEMS = new ArrayList<>();
  public static final List<Motor> MOTORS = new ArrayList<>();

  public record Motor(String name, OpenLoopIO motor, Voltage minOutput, Voltage maxOutput) {}

  {
    SUBSYSTEMS.add(this);
  }

  public SubsystemDM() {
    super();
  }

  public SubsystemDM(String name) {
    super(name);
  }

  public final void registerTestableModule(
      String name, OpenLoopIO motor, Voltage minOutput, Voltage maxOutput) {
    MOTORS.add(new Motor(name, motor, minOutput, maxOutput));
  }

  public void exportDevelopmentAutonomous(LoggedDashboardChooser<Command> autoChooser) {}
}
