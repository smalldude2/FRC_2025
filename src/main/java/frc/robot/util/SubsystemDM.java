package frc.robot.util;

import edu.wpi.first.hal.ControlWord;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class extends the wpilib provided {@link SubsystemBase} and provides methods to expose debug
 * autonomous routines (eg. sysid routines) and hook motors for our open loop testing mode
 *
 * <p>Implementors should override {@link SubsystemDM#exportDevelopmentAutonomous} to export any
 * auto routines that should be avaible in development builds Implementors should call {@link
 * SubsystemDM#registerTestableModule} with each open loop controllable IO implementation they
 * contain
 *
 * <p>When {@link frc.robot.RobotContainer} creates the autonomous chooser in a development build,
 * it iterates over {@link SubsystemDM#ALL_SUBSYSTEMS} and calls {@link
 * SubsystemDM#exportDevelopmentAutonomous} to include the "debug" autonomous routines in the auto
 * chooser dropdown
 */
public abstract class SubsystemDM extends SubsystemBase {
  /** List to store all our subsystems */
  public static final List<SubsystemDM> ALL_SUBSYSTEMS = new ArrayList<>();

  /** List to store all our motors */
  public static final List<Motor> ALL_MOTORS = new ArrayList<>();

  /** Instantiates the class that implements the onEnable and onDisable hooks */
  // This class "uses" it self by hooking into the command scheduler
  @SuppressWarnings("unused")
  private static final SubsystemModeHook SUBSYSTEM_MODE_HOOK = new SubsystemModeHook();

  /** List to store all the motors in a specific subsystem */
  public final List<Motor> motors = new ArrayList<>();

  /**
   * Record to store a open loop controllable motor, its name, and the suggested max input and
   * output
   */
  public record Motor(String name, OpenLoopIO motor, Voltage minOutput, Voltage maxOutput) {}

  // Hooks object init to add a reference to this subsystem to the ALL_SUBSYSTEMS
  // list
  {
    ALL_SUBSYSTEMS.add(this);
  }

  /**
   * Constructor that infers name
   *
   * @param name The name of the subsystem
   */
  public SubsystemDM() {
    super();
  }

  /**
   * Constructor with custom name
   *
   * @param name The name of the subsystem
   */
  public SubsystemDM(String name) {
    super(name);
  }

  public void onEnable(ControlWord controlWord) {}

  public void onDisable(ControlWord controlWord) {}

  /**
   * Registers a motor to be included in the open loop test mode
   *
   * @param name The name the motor should have in the ui
   * @param module A reference to the motor IO impl
   * @param minOutput The minimum output voltage applied to the motor in open loop control
   * @param maxOutput The maximum output voltage applied to the motor in open loop control
   */
  public final void registerTestableModule(
      String name, OpenLoopIO module, Voltage minOutput, Voltage maxOutput) {
    var motor = new Motor(name, module, minOutput, maxOutput);

    ALL_MOTORS.add(motor);
    motors.add(motor);
  }

  /**
   * This method is called when build the auto chosser dropdown in a development build.
   *
   * <p>Usually overriden to expose sysid characterisation routines
   *
   * @param autoChooser A reference to the auto chooser dropdown
   */
  public void exportDevelopmentAutonomous(LoggedDashboardChooser<Command> autoChooser) {}

  /**
   * This class implements the onEnable and onDisable methods provided in SubsystemDM by registering
   * a fake subsystem and polling the robots current status
   */
  private static class SubsystemModeHook implements Subsystem {
    // Store the current and previous status
    private ControlWord lastControlWord = new ControlWord();
    private ControlWord currentControlWord = new ControlWord();

    private SubsystemModeHook() {
      // Hook into the CommandScheduler
      CommandScheduler.getInstance().registerSubsystem(this);
    }

    @Override
    public void periodic() {
      // Read the current state
      DriverStation.refreshControlWordFromCache(currentControlWord);

      // Check if we just got enabled
      if (currentControlWord.getEnabled() && !lastControlWord.getEnabled()) {
        for (SubsystemDM subsystem : ALL_SUBSYSTEMS) {
          subsystem.onEnable(currentControlWord);
        }
      }

      // Check if we just got disabled
      if (!currentControlWord.getEnabled() && lastControlWord.getEnabled()) {
        for (SubsystemDM subsystem : ALL_SUBSYSTEMS) {
          subsystem.onDisable(currentControlWord);
        }
      }

      // Move the current state into the previous state
      lastControlWord.update(currentControlWord);
    }
  }
}
