package frc.robot.subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs.ShooterConfigs;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.ShooterConstants;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/** Controls the four shooter motors as one velocity-controlled flywheel. */
public class ShooterSubsystem extends SubsystemBase {
  private static final double SECONDS_PER_MINUTE = 60.0;

  private final TalonFX leader = new TalonFX(CANConstants.kShooterTopLeft);
  private final TalonFX[] motors = {
    leader,
    new TalonFX(CANConstants.kShooterBottomLeft),
    new TalonFX(CANConstants.kShooterBottomRight),
    new TalonFX(CANConstants.kShooterTopRight)
  };
  private final NeutralOut idleRequest = new NeutralOut();
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0).withEnableFOC(true);
  private final BooleanSupplier conveyorRunning;
  private boolean running;
  private double commandedRps;

  public ShooterSubsystem(BooleanSupplier conveyorRunning) {
    this.conveyorRunning = conveyorRunning;
    for (TalonFX motor : motors) {
      motor.getConfigurator().apply(ShooterConfigs.rollerConfig);
      motor.setNeutralMode(NeutralModeValue.Coast);
    }
    motors[1].setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Aligned));
    motors[2].setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Opposed));
    motors[3].setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Opposed));
  }

  public void runShooter(double velocityRps) {
    running = true;
    commandedRps = velocityRps;
    commandVelocity();
  }

  /** Restarts the shooter at its most recently commanded LUT-derived setpoint. */
  public void resumeShooter() {
    if (commandedRps != 0.0) {
      running = true;
      commandVelocity();
    }
  }

  public void stopShooter() {
    running = false;
    commandIdle();
  }

  public boolean isAtTargetSpeed() {
    if (!running || commandedRps == 0.0) {
      return false;
    }

    return getVelocityErrorRps() <= ShooterConstants.kMinimumAcceptableClosedLoopErrorRps;
  }

  public double getVelocityRps() {
    return leader.getVelocity().getValueAsDouble();
  }

  public double getVelocityErrorRps() {
    return Math.abs(getVelocityRps() - commandedRps);
  }

  /** Returns the active motor-speed setpoint for logging. */
  public double getCommandedRps() {
    return commandedRps;
  }

  @Override
  public void periodic() {
    if (running) commandVelocity(); else commandIdle();

    double velocity = getVelocityRps();
    Logger.recordOutput("Shooter/Running", running);
    Logger.recordOutput("Shooter/TargetRPS", commandedRps);
    Logger.recordOutput("Shooter/CommandedRPM", commandedRps * SECONDS_PER_MINUTE);
    Logger.recordOutput("Shooter/LeaderVelocityRPS", velocity);
    Logger.recordOutput("Shooter/LeaderVelocityRPM", velocity * SECONDS_PER_MINUTE);
    Logger.recordOutput("Shooter/DrumVelocityRPS", velocity / ShooterConstants.kMotorToDrumRatio);
    Logger.recordOutput(
        "Shooter/AtTargetSpeed",
        running
            && commandedRps != 0.0
            && Math.abs(velocity - commandedRps)
                <= ShooterConstants.kMinimumAcceptableClosedLoopErrorRps);
    Logger.recordOutput("Shooter/UsingFeedingGains", conveyorRunning.getAsBoolean());
    Logger.recordOutput(
        "Shooter/LeaderStatorCurrentAmps", leader.getStatorCurrent().getValueAsDouble());
    Logger.recordOutput(
        "Shooter/LeaderSupplyCurrentAmps", leader.getSupplyCurrent().getValueAsDouble());
  }

  private void commandVelocity() {
    leader.setControl(
        velocityRequest
            .withVelocity(commandedRps)
            .withSlot(conveyorRunning.getAsBoolean() ? 1 : 0));
  }

  private void commandIdle() {
    leader.setControl(idleRequest);
  }

  record ModelInputs(boolean running, double target) {}

  TalonFX getLeaderMotor() { return leader; }
  ModelInputs getModelInputs() {
    return new ModelInputs(running, commandedRps);
  }
}
