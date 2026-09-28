package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import org.littletonrobotics.junction.Logger;

/** Jerk-limited approximation of the intake TalonFX Motion Magic profile. */
public final class IntakePivotSim extends SubsystemBase {
  private static final double DT = 0.02;
  private final IntakePivotSubsystem intake;
  private double position = IntakeConstants.kRetractedPositionRotations;
  private double velocity;
  private double acceleration;

  public IntakePivotSim(IntakePivotSubsystem intake) {
    if (Constants.currentMode != Constants.Mode.SIM) {
      throw new IllegalStateException("IntakePivotSim may only be created in SIM mode");
    }
    this.intake = intake;
  }

  @Override
  public void periodic() {
    if (Constants.currentMode != Constants.Mode.SIM) return;
    updateProfile();
    var simState = intake.getPivotMotor().getSimState();
    simState.setSupplyVoltage(RobotController.getBatteryVoltage());
    simState.setRawRotorPosition(position * IntakeConstants.kPivotGearRatio);
    simState.setRotorVelocity(velocity * IntakeConstants.kPivotGearRatio);
    Logger.recordOutput("Intake/Pivot/SimVelocityRPS", velocity);
    Logger.recordOutput("Intake/Pivot/SimAccelerationRPS2", acceleration);
  }

  private void updateProfile() {
    double target = intake.getTargetPosition();
    double cruiseVelocity = intake.getCruiseVelocity();
    double maxAcceleration = intake.getAcceleration();
    double maxJerk = intake.getJerk();
    double error = target - position;
    if (Math.abs(error) < 1e-6 && Math.abs(velocity) < 1e-4) {
      position = target;
      velocity = acceleration = 0.0;
      return;
    }

    double direction = Math.signum(error);
    double stoppingVelocity = Math.sqrt(2.0 * Math.max(0.0, maxAcceleration) * Math.abs(error));
    double desiredVelocity = direction * Math.min(cruiseVelocity, stoppingVelocity);
    double desiredAcceleration = MathUtil.clamp(
        (desiredVelocity - velocity) / DT, -maxAcceleration, maxAcceleration);
    acceleration += MathUtil.clamp(
        desiredAcceleration - acceleration, -maxJerk * DT, maxJerk * DT);
    velocity = MathUtil.clamp(
        velocity + acceleration * DT, -cruiseVelocity, cruiseVelocity);

    double nextPosition = position + velocity * DT;
    if (Math.signum(target - nextPosition) != direction) {
      position = target;
      velocity = acceleration = 0.0;
    } else {
      position = nextPosition;
    }
  }

}
