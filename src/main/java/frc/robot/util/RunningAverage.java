package frc.robot.util;

public class RunningAverage {
  private final double[] values;
  private int nextIndex = 0;

  public RunningAverage(int length) {
    values = new double[length];
  }

  public void addMeasurement(double measurement) {
    values[nextIndex] = measurement;
    nextIndex++;
    nextIndex %= values.length;
  }

  public double getAverage() {
    double sum = 0;
    for (double value : values) {
      sum += value;
    }
    return sum / values.length;
  }
}
