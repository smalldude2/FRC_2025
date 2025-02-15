package frc.robot.util;

import java.io.PrintStream;
import java.text.DateFormat;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.TimeZone;

/** A simple helper class for logging to the console */
public class Log {
  /**
   * Logs a plain string to the console
   *
   * @param s The string to log
   */
  public static void log(String s) {
    DateFormat dateFormat = new SimpleDateFormat("HH:mm:ss-SSS ");
    dateFormat.setTimeZone(TimeZone.getTimeZone("America/New_York"));
    Date date = new Date();
    System.out.println(dateFormat.format(date) + s);
  }

  /**
   * Logs a format string to the console
   *
   * @param pattern   The format string
   * @param arguments The objects to substitute into the format string
   * @see PrintStream#printf(String, Object...)
   */
  public static void logf(String pattern, Object... arguments) {
    try {
      DateFormat dateFormat = new SimpleDateFormat("HH:mm:ss-SSS ");
      dateFormat.setTimeZone(TimeZone.getTimeZone("America/New_York"));
      System.out.printf((dateFormat.format(new Date()) + pattern + "\n"), arguments);
    } catch (Exception e) {
      System.err.println("\nAn error occurred while logging! Pattern: " + pattern);
      e.printStackTrace();
    }
  }
}
