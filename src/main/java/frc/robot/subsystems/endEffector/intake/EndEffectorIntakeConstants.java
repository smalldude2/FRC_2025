package frc.robot.subsystems.endEffector.intake;

public class EndEffectorIntakeConstants {

  // CAN ID
  public static final int effectorIntakeMotorCanId = 34;

  // Intake Speed Settings
  public static final double intake_speed = 0.5;
  public static final double reverse_speed = -0.5;
  public static final double holding_speed = 0.1;

  // Current limit settings
  public static final int current_limit = 30; // Current limit in amps (e.g., 40A)
  public static final int max_current = 40; // Current limit in amps (e.g., 40A)

  // Inversion Settings
  public static final boolean effectorIntakeMotorInverted = false;
}
