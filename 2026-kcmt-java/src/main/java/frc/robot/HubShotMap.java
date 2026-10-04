package frc.robot;

import frc.firecontrol.ShotLUT;

/** Calibrated fixed-angle hub shots, interpolated by distance. */
public final class HubShotMap {
  public static final double LAUNCH_ANGLE_DEGREES = 26.0;
  private static final double SECONDS_PER_MINUTE = 60.0;
  private static final ShotLUT LUT = createLut();

  private HubShotMap() {}

  /** Returns the interpolated shooter motor setpoint in rotations per second. */
  public static double getMotorRps(double distanceMeters) {
    return LUT.getRPM(distanceMeters) / SECONDS_PER_MINUTE;
  }

  private static ShotLUT createLut() {
    ShotLUT lut = new ShotLUT();
    putRps(lut, 1.8, -54.0);
    putRps(lut, 2.5, -58.0);
    putRps(lut, 3.0, -63.0);
    putRps(lut, 3.5, -66.5);
    putRps(lut, 4.0, -70.0);
    return lut;
  }

  private static void putRps(ShotLUT lut, double distanceMeters, double motorRps) {
    // ShotLUT stores RPM. TOF is intentionally zero because SOTM is not in use.
    lut.put(
        distanceMeters,
        motorRps * SECONDS_PER_MINUTE,
        LAUNCH_ANGLE_DEGREES,
        0.0);
  }
}
