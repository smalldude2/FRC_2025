package frc.robot;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.util.SubsystemDM;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Implements a test mode allowing each of the robot's motors to be driven open loop by the triggers
 * on the controller
 *
 * <p>Exports a dropdown to shuffleboard to select the motor to test
 */
public class MotorTest {
  private final CommandXboxController controller = new CommandXboxController(0);
  private final LoggedDashboardChooser<SubsystemDM.Motor> motorChooser;

  public MotorTest() {
    // Set up auto routines
    motorChooser = new LoggedDashboardChooser<>("Motor Testing");

    motorChooser.addDefaultOption("None", null);

    // Set up development auto routines
    for (SubsystemDM.Motor motor : SubsystemDM.ALL_MOTORS) {
      motorChooser.addOption(motor.name(), motor);
    }
  }

  public void testPeriodic() {
    SubsystemDM.Motor motor = motorChooser.get();

    if (motor != null) {
      double leftTrigger = controller.getLeftTriggerAxis();
      double rightTrigger = controller.getRightTriggerAxis();

      double alpha = rightTrigger - leftTrigger;

      double output;
      if (alpha > 0.0) {
        output = alpha * motor.maxOutput().in(Units.Volts);
      } else {
        output = -alpha * motor.minOutput().in(Units.Volts);
      }

      motor.motor().setOpenLoop(Units.Volts.of(output));
    }

    for (SubsystemDM.Motor motor2 : SubsystemDM.ALL_MOTORS) {
      if (motor2 != motor) {
        motor2.motor().setOpenLoop(Units.Volts.zero());
      }
    }
  }
}
