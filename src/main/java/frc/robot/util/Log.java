package frc.robot.util;

import java.text.DateFormat;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.TimeZone;

public class Log {
    public static void log(String s) {
        DateFormat dateFormat = new SimpleDateFormat("HH:mm:ss-SSS ");
        dateFormat.setTimeZone(TimeZone.getTimeZone("America/New_York"));
        Date date = new Date();
        System.out.println(dateFormat.format(date) + s);
    }

    public static void logf(String pattern, Object... arguments) {
        try {
            DateFormat dateFormat = new SimpleDateFormat("HH:mm:ss-SSS ");
            dateFormat.setTimeZone(TimeZone.getTimeZone("America/New_York"));
            System.out.printf((dateFormat.format(new Date()) + pattern), arguments);
        } catch (Exception e) {
            System.err.println("\nAn error occurred while logging! Pattern: " + pattern);
            e.printStackTrace();
        }
    }
}
