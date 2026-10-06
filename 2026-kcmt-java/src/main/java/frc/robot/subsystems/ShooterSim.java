package frc.robot.subsystems;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

/** Minimal shooter simulation that applies the commanded velocity immediately. */
public class ShooterSim extends SubsystemBase {
  private static final double ROBOT_PERIOD_SECONDS = 0.02;
  private static final int MOTOR_COUNT = 4;
  // Motor rotations per drum rotation for the 41-tooth motor and 24-tooth drum pulleys.
  private static final double MOTOR_TO_DRUM_RATIO = 41.0 / 24.0;
  private static final double DRUM_RADIUS_METERS = Units.inchesToMeters(2.5);
  private static final double DRUM_MOI_KG_METERS_SQUARED =
      40.0 * 0.45359237 * Units.inchesToMeters(1.0) * Units.inchesToMeters(1.0);
  private static final double FUEL_DIAMETER_METERS = Units.inchesToMeters(5.91);
  private static final double FUEL_MASS_KG = Units.lbsToKilograms(0.5);
  private static final double FUEL_PER_SECOND = 30.0;
  // Fraction of drum energy loss that becomes fuel kinetic energy. Keep at 1.0 for the ideal
  // model; reduce as losses from compression, heat, sound, and slip are characterized.
  private static final double SHOOTING_EFFICIENCY = 1.0;
  // Uniform-sphere approximation. Under complete backspin, the fuel surface opposite the drum is
  // stationary, so center speed is half drum surface speed and omega = v / fuel radius.
  private static final double FUEL_MOI_FACTOR = 2.0 / 5.0;
  private static final double RECOVERY_TOLERANCE_DRUM_RPS = 0.1;

  private final ShooterSubsystem shooter;
  private double rotorPositionRotations;

  /** Creates the scheduled robot simulator. Only valid in SIM mode. */
  public ShooterSim(ShooterSubsystem shooter) {
    if (Constants.currentMode != Constants.Mode.SIM) {
      throw new IllegalStateException("ShooterSim may only be attached in SIM mode");
    }
    this.shooter = shooter;
  }

  @Override
  public void periodic() {
    var inputs = shooter.getModelInputs();
    double velocityRps = inputs.running() ? inputs.target() : 0.0;
    rotorPositionRotations += velocityRps * ROBOT_PERIOD_SECONDS;

    var simState = shooter.getLeaderMotor().getSimState();
    simState.setSupplyVoltage(RobotController.getBatteryVoltage());
    simState.setRawRotorPosition(rotorPositionRotations);
    simState.setRotorVelocity(velocityRps);
  }
}
