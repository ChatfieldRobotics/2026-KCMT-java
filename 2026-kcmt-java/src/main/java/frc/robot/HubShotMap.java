package frc.robot;

import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.ShooterConstants;

/** Calibrated fixed-angle hub shots, interpolated by distance. */
public final class HubShotMap {
  //public static final double LAUNCH_ANGLE_DEGREES = 26.0;
  private HubShotMap() {}

  /** Returns the interpolated constant shooter motor setpoint in rotations per second. */
  public static double getMotorRps(double distanceMeters) {
    double[] distances = ShooterConstants.kHubShotDistancesMeters;
    double[] motorRps = ShooterConstants.kHubShotMotorRps;

    if (distanceMeters <= distances[0]) return motorRps[0];
    int last = distances.length - 1;
    if (distanceMeters >= distances[last]) return motorRps[last];

    for (int i = 1; i < distances.length; i++) {
      if (distanceMeters <= distances[i]) {
        double interpolation =
            MathUtil.inverseInterpolate(distances[i - 1], distances[i], distanceMeters);
        return MathUtil.interpolate(motorRps[i - 1], motorRps[i], interpolation);
      }
    }

    return motorRps[last];
  }
}
