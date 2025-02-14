// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.util;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import java.util.function.Supplier;

/** Helper class for handling errors from Phoenix 6 devices */
public class Phoenix6Util {
  /** Stores whether any error was has been detected by other utility methods. */
  public static boolean phoenix6StickyFault = false;

  /**
   * Processes a value from a pheonix 6 device only if the value is valid.
   *
   * @param supplier The code that performs the action on the device and produces a value
   * @param consumer The code that acts on the produced value provided that the device did not raise
   *     an error
   */
  public static <T> void ifOk(Supplier<StatusSignal<T>> supplier, Consumer<T> consumer) {
    StatusSignal<T> value = supplier.get();
    if (value.getStatus() == StatusCode.OK
        || value.getStatus() == StatusCode.StatusCodeNotInitialized) {
      consumer.accept(value.getValue());
    } else {
      phoenix6StickyFault = true;
    }
  }

  /**
   * Processes a value from a pheonix 6 device only if the value is valid.
   *
   * @param supplier The code that performs the action on the device and produces a value
   * @param consumer The code that acts on the produced value provided that the device did not raise
   *     an error
   */
  public static <T> void ifOk(Supplier<StatusSignal<T>> supplier, DoubleConsumer consumer) {
    StatusSignal<T> value = supplier.get();
    if (value.getStatus() == StatusCode.OK
        || value.getStatus() == StatusCode.StatusCodeNotInitialized) {
      consumer.accept(value.getValueAsDouble());
    } else {
      phoenix6StickyFault = true;
    }
  }

  /**
   * Attempts to run the command until no error is produced.
   *
   * @param maxAttempts The maximum number of time to attempt the provided action
   * @param command The action to perform
   */
  public static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
    for (int i = 0; i < maxAttempts; i++) {
      var error = command.get();
      if (error == StatusCode.OK || error == StatusCode.StatusCodeNotInitialized) {
        break;
      } else {
        phoenix6StickyFault = true;
      }
    }
  }
}
