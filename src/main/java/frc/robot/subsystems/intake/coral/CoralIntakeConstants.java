package frc.robot.subsystems.intake.coral;

public class CoralIntakeConstants {
  // TODO: Need to know the actual values
  public static final double forwardPower = 0.6 * 12.0;
  public static final double reversePower = -0.6 * 12.0;

  public static final double countsPerRev = 4.0 * 44.4;

  public static final double maxCurrent = 30.0;
  public static final double maxCurrentTime = 1.0;
  public static final int maxStatorCurrent = 60;

  public static final double fullyInCurrent = 5.0;
  public static final int fullyInCurrentLimitMaxCycles = 3;

  public static final int coralIntakeTopMotorCanId = 50;
  public static final int coralIntakeBottomMotorCanId = 51;

  public enum Position {
    Top(true, coralIntakeTopMotorCanId),
    Bottom(false, coralIntakeBottomMotorCanId);

    private final boolean inverted;
    private final int canid;

    Position(Boolean inverted, int canid) {
      this.inverted = inverted;
      this.canid = canid;
    }

    public boolean inverted() {
      return this.inverted;
    }

    public int canid() {
      return this.canid;
    }
  }
}
