package frc.robot.util;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/** A SmartDashboard number that reports when its live value changes. */
public final class TunableNumber {
  private final String key;
  private double value;

  public TunableNumber(String key, double defaultValue) {
    this.key = key;
    value = defaultValue;
    SmartDashboard.putNumber(key, defaultValue);
  }

  public double get() {
    return SmartDashboard.getNumber(key, value);
  }

  private boolean update() {
    double newValue = get();
    if (newValue == value) return false;
    value = newValue;
    return true;
  }

  /** Runs the callback once when one or more supplied dashboard values change. */
  public static void ifChanged(Runnable callback, TunableNumber... numbers) {
    boolean changed = false;
    for (TunableNumber number : numbers) changed |= number.update();
    if (changed) callback.run();
  }
}
