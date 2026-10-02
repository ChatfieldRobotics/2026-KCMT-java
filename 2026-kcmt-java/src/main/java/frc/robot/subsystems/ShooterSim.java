package frc.robot.subsystems;

import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

/** Minimal shooter simulation that applies the commanded velocity immediately. */
public class ShooterSim extends SubsystemBase {
  private static final double ROBOT_PERIOD_SECONDS = 0.02;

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
