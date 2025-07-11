package frc.robot.util;

public class Rounds {
  public static double round0(double d) {
    return Math.round(d);
  }

  public static double round1(double d) {
    return Math.round(d * 10D) / 10D;
  }

  public static double round2(double d) {
    return Math.round(d * 100D) / 100D;
  }

  public static double round3(double d) {
    return Math.round(d * 1000D) / 1000D;
  }

  public static double round4(double d) {
    return Math.round(d * 10000) / 10000.0;
  }
}
