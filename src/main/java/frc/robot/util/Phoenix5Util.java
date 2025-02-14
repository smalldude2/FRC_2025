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

import com.ctre.phoenix.ErrorCode;
import com.ctre.phoenix.motorcontrol.can.BaseMotorController;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Helper class for handling errors from Phoenix 5 motor controllers */
public class Phoenix5Util {
  /** Stores whether any error was has been detected by other utility methods. */
  public static boolean phoenix5StickyFault = false;

  /**
   * Processes a value from a pheonix 5 motor controller only if the value is valid.
   *
   * @param motor A reference to the motor controller the `supplier` acts on
   * @param supplier The code that performs the action on the motor controller and produces a value
   * @param consumer The code that acts on the produced value provided that the device did not raise
   *     an error
   */
  public static <T> void ifOk(
      BaseMotorController motor, Supplier<T> supplier, Consumer<T> consumer) {
    T value = supplier.get();
    ErrorCode error = motor.getLastError();
    if (error == ErrorCode.OK) {
      consumer.accept(value);
    } else {
      phoenix5StickyFault = true;
    }
  }

  /**
   * Processes a value from a pheonix 5 motor controller only if the value is valid.
   *
   * @param motor A reference to the motor controller the `supplier` acts on
   * @param supplier The code that performs the action on the device and produces a value
   * @param consumer The code that acts on the produced value provided that the device did not raise
   *     an error
   */
  public static <T> void ifOk(
      BaseMotorController motor, DoubleSupplier supplier, DoubleConsumer consumer) {
    double value = supplier.getAsDouble();
    ErrorCode error = motor.getLastError();
    if (error == ErrorCode.OK) {
      consumer.accept(value);
    } else {
      phoenix5StickyFault = true;
    }
  }

  /**
   * Attempts to run the command until no error is produced.
   *
   * @param maxAttempts The maximum number of time to attempt the provided action
   * @param command The action to perform
   */
  public static void tryUntilOk(int maxAttempts, Supplier<ErrorCode> command) {
    for (int i = 0; i < maxAttempts; i++) {
      var error = command.get();
      if (error == ErrorCode.OK) {
        break;
      } else {
        phoenix5StickyFault = true;
      }
    }
  }

  /**
   * Attempts to run the command until no error is produced.
   *
   * @param motor A reference to the motor controller the `supplier` acts on
   * @param maxAttempts The maximum number of time to attempt the provided action
   * @param command The action to perform
   */
  public static void tryUntilOk(BaseMotorController motor, int maxAttempts, Runnable command) {
    for (int i = 0; i < maxAttempts; i++) {
      command.run();
      ErrorCode error = motor.getLastError();
      if (error == ErrorCode.OK) {
        break;
      } else {
        phoenix5StickyFault = true;
      }
    }
  }
}
