package frc.robot.util;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public abstract class SubsystemDM extends SubsystemBase {
  public static final List<SubsystemDM> SUBSYSTEMS = new ArrayList<>();

  {
    SUBSYSTEMS.add(this);
  }

  public SubsystemDM() {
    super();
  }

  public SubsystemDM(String name) {
    super(name);
  }

  public void exportDevelopmentAutonomous(LoggedDashboardChooser<Command> autoChooser) {}
}
