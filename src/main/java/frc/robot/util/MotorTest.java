package frc.robot.util;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.util.hid.SmartHIDXbox;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Implements a test mode allowing each of the robot's motors to be driven open loop by the triggers
 * on the controller
 *
 * <p>Exports a dropdown to shuffleboard to select the motor to test
 */
public class MotorTest {
  private final SmartHIDXbox controller;
  private final LoggedDashboardChooser<SubsystemDM.Motor> motorChooser;
  private Command holdAllSubsystems = null;

  public MotorTest(SmartHIDXbox controller) {
    this.controller = controller;

    // Setup motor selection drop down
    motorChooser = new LoggedDashboardChooser<>("Motor Testing");
    motorChooser.addDefaultOption("None", null);
    for (SubsystemDM.Motor motor : SubsystemDM.ALL_MOTORS) {
      motorChooser.addOption(motor.name(), motor);
    }
  }

  // Schedule a command that requires all subsystems
  public void testInit() {
    if (holdAllSubsystems != null) {
      holdAllSubsystems.cancel();
    }

    holdAllSubsystems =
        Commands.idle(SubsystemDM.ALL_SUBSYSTEMS.toArray(new SubsystemDM[0]))
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
    holdAllSubsystems.schedule();
  }

  public void testPeriodic() {
    SubsystemDM.Motor motor = motorChooser.get();

    if (motor != null) {
      double leftTrigger = controller.getLeftTriggerAxis();
      double rightTrigger = controller.getRightTriggerAxis();

      double alpha = rightTrigger - leftTrigger;

      double output;
      if (alpha > 0.0) {
        output = alpha * motor.maxOutput().in(Volts);
      } else {
        output = -alpha * motor.minOutput().in(Volts);
      }

      motor.motor().setOpenLoop(Volts.of(output));
    }

    for (SubsystemDM.Motor motor2 : SubsystemDM.ALL_MOTORS) {
      if (motor2 != motor) {
        motor2.motor().setOpenLoop(Volts.zero());
      }
    }
  }

  // Cancels all our command that holds all subsystems
  public void testExit() {
    if (holdAllSubsystems != null) {
      holdAllSubsystems.cancel();
    }
  }
}
