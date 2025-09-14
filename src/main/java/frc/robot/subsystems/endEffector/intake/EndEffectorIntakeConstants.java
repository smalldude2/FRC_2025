package frc.robot.subsystems.endEffector.intake;

public class EndEffectorIntakeConstants {

  // CAN ID
  public static final int effectorIntakeMotorCanId = 34;

  // Intake Coral Speed Settings
  public static final double INTAKE_SPEED_CORAL = -1;
  public static final double REVERSE_SPEED_CORAL = 0.4; // was .5
  public static final double HOLDING_SPEED_CORAL = -0.1;

  // Intake ALgae Speed Settings
  public static final double INTAKE_SPEED_ALGAE = -.5;
  public static final double REVERSE_SPEED_ALGAE = .5;
  public static final double HOLDING_SPEED_ALGAE = -.3;

  // Current Coral limit settings
  public static final int CURRENT_LIMIT_CORAL = 20; // Current limit in amps (e.g., 40A)
  public static final int MAX_CURRENT_CORAL = 30; // Current limit in amps (e.g., 40A)

  // Current Algae Limit Settings

  public static final int CURRENT_LIMIT_ALGAE = 60; // Current limit in amps (e.g., 40A)
  public static final int MAX_CURRENT_ALGAE = 70; // Current limit in amps (e.g., 40A)

  // Inversion Settings
  public static final boolean effectorIntakeMotorInverted = false;
}
