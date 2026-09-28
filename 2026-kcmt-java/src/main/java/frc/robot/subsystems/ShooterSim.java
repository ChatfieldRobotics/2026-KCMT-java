package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.ShooterConstants;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/** Physics model for the geared shooter drum, its four motors, and fuel energy extraction. */
public class ShooterSim extends SubsystemBase {
  private static final double ROBOT_PERIOD_SECONDS = 0.02;
  private static final double TALON_PERIOD_SECONDS = 0.001;
  private static final double RECOVERY_SETTLE_TIME_SECONDS = 0.005;
  private static final int TALON_STEPS_PER_ROBOT_LOOP =
      (int) (ROBOT_PERIOD_SECONDS / TALON_PERIOD_SECONDS);

  private final DCMotor gearbox = DCMotor.getKrakenX60Foc(ShooterConstants.kSimMotorCount);
  private final double motorToDrumRatio;
  private final double shootingEfficiency;
  private final DCMotorSim drumSim;
  private final ShooterSubsystem runtimeShooter;
  private final BooleanSupplier runtimeFeeding;

  private boolean feeding;
  private double fuelAccumulator;
  private double previousErrorRps;
  private double lastFuelEnergyJoules;
  private double lastDrumEnergyLossJoules;
  private double lastSpeedDropRps;
  private double preImpactMotorRps;
  private double elapsedSeconds;
  private double lastImpactTimestampSeconds = -1.0;
  private double lastRecoverySeconds;
  private boolean waitingForRecovery;
  private double recoveryInToleranceSeconds;
  private double highSupplyDemandSeconds;
  private double peakRequestedCurrentPerMotorAmps;
  private double peakAppliedCurrentPerMotorAmps;
  private double lastLoopPeakAppliedCurrentPerMotorAmps;
  private double runtimeRotorPosition;

  public ShooterSim() {
    this(ShooterConstants.kMotorToDrumRatio, ShooterConstants.kSimShootingEfficiency, null, null);
  }

  ShooterSim(double motorToDrumRatio) {
    this(motorToDrumRatio, 1.0, null, null);
  }

  ShooterSim(double motorToDrumRatio, double shootingEfficiency) {
    this(motorToDrumRatio, shootingEfficiency, null, null);
  }

  /** Creates the scheduled robot simulator. Only valid in SIM mode. */
  public ShooterSim(ShooterSubsystem shooter, BooleanSupplier feeding) {
    this(
        ShooterConstants.kMotorToDrumRatio,
        ShooterConstants.kSimShootingEfficiency,
        shooter,
        feeding);
    if (Constants.currentMode != Constants.Mode.SIM) {
      throw new IllegalStateException("ShooterSim may only be attached in SIM mode");
    }
  }

  private ShooterSim(
      double motorToDrumRatio,
      double shootingEfficiency,
      ShooterSubsystem runtimeShooter,
      BooleanSupplier runtimeFeeding) {
    if (shootingEfficiency <= 0.0 || shootingEfficiency > 1.0) {
      throw new IllegalArgumentException("Shooting efficiency must be in (0, 1]");
    }
    this.motorToDrumRatio = motorToDrumRatio;
    this.shootingEfficiency = shootingEfficiency;
    this.runtimeShooter = runtimeShooter;
    this.runtimeFeeding = runtimeFeeding;
    drumSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                gearbox, ShooterConstants.kDrumMoiKgMetersSquared, motorToDrumRatio),
            gearbox);
  }

  @Override
  public void periodic() {
    if (runtimeShooter == null || Constants.currentMode != Constants.Mode.SIM) return;
    var inputs = runtimeShooter.getModelInputs();
    setFeeding(runtimeFeeding.getAsBoolean());
    update(
        inputs.running(), inputs.target(), inputs.kS(), inputs.kV(), inputs.kP(), inputs.kI(),
        inputs.kD(), inputs.statorLimit(), inputs.supplyLimit(), inputs.supplyLowerLimit(),
        inputs.supplyLowerTime());

    double velocity = getMotorVelocityRps();
    runtimeRotorPosition += velocity * ROBOT_PERIOD_SECONDS;
    var simState = runtimeShooter.getLeaderMotor().getSimState();
    simState.setSupplyVoltage(RobotController.getBatteryVoltage());
    simState.setRawRotorPosition(runtimeRotorPosition);
    simState.setRotorVelocity(velocity);
  }

  /** Advances the motor/controller model by one 20 ms robot loop. */
  public void update(
      boolean running,
      double targetMotorRps,
      double kS,
      double kV,
      double kP,
      double kI,
      double kD) {
    update(
        running,
        targetMotorRps,
        kS,
        kV,
        kP,
        kI,
        kD,
        ShooterConstants.kStatorCurrentLimitAmps,
        ShooterConstants.kSupplyCurrentLimitAmps,
        ShooterConstants.kSupplyCurrentLowerLimitAmps,
        ShooterConstants.kSupplyCurrentLowerTimeSeconds);
  }

  public void update(
      boolean running,
      double targetMotorRps,
      double kS,
      double kV,
      double kP,
      double kI,
      double kD,
      double statorCurrentLimitAmps,
      double supplyCurrentLimitAmps,
      double supplyCurrentLowerLimitAmps,
      double supplyCurrentLowerTimeSeconds) {
    lastLoopPeakAppliedCurrentPerMotorAmps = 0.0;
    for (int i = 0; i < TALON_STEPS_PER_ROBOT_LOOP; i++) {
      updateTalon(
          running,
          targetMotorRps,
          kS,
          kV,
          kP,
          kI,
          kD,
          statorCurrentLimitAmps,
          supplyCurrentLimitAmps,
          supplyCurrentLowerLimitAmps,
          supplyCurrentLowerTimeSeconds);
    }

    Logger.recordOutput("Shooter/Sim/FuelEnergyJoules", lastFuelEnergyJoules);
    Logger.recordOutput("Shooter/Sim/DrumEnergyLossJoules", lastDrumEnergyLossJoules);
    Logger.recordOutput(
        "Shooter/Sim/AverageFuelPowerWatts",
        lastDrumEnergyLossJoules * ShooterConstants.kFuelPerSecond);
    Logger.recordOutput("Shooter/Sim/LastSpeedDropRPS", lastSpeedDropRps);
    Logger.recordOutput("Shooter/Sim/LastRecoverySeconds", lastRecoverySeconds);
  }

  private void updateTalon(
      boolean running,
      double targetMotorRps,
      double kS,
      double kV,
      double kP,
      double kI,
      double kD,
      double statorCurrentLimitAmps,
      double supplyCurrentLimitAmps,
      double supplyCurrentLowerLimitAmps,
      double supplyCurrentLowerTimeSeconds) {
    elapsedSeconds += TALON_PERIOD_SECONDS;
    double desiredMotorRps = running ? targetMotorRps : 0.0;
    double errorRps = desiredMotorRps - getMotorVelocityRps();
    double derivativeRpsPerSecond = (errorRps - previousErrorRps) / TALON_PERIOD_SECONDS;

    // Phoenix TorqueCurrentFOC gains produce current per Talon in amps. Convert total requested
    // current to voltage so DCMotorSim enforces the Kraken X60 FOC speed/torque curve.
    double currentPerMotorAmps =
        (running ? kS * Math.signum(desiredMotorRps) : 0.0)
            + kV * desiredMotorRps
            + kP * errorRps
            + kI * 0.0
            + kD * derivativeRpsPerSecond;
    peakRequestedCurrentPerMotorAmps =
        Math.max(peakRequestedCurrentPerMotorAmps, Math.abs(currentPerMotorAmps));
    currentPerMotorAmps =
        MathUtil.clamp(
            currentPerMotorAmps,
            -statorCurrentLimitAmps,
            statorCurrentLimitAmps);
    double motorSpeedRadPerSec =
        drumSim.getAngularVelocityRadPerSec() * motorToDrumRatio;
    double backEmfVolts = motorSpeedRadPerSec / gearbox.KvRadPerSecPerVolt;
    double unconstrainedVolts = currentPerMotorAmps * gearbox.rOhms
        * ShooterConstants.kSimMotorCount + backEmfVolts;
    double unconstrainedSupplyAmpsPerMotor =
        Math.abs(currentPerMotorAmps * MathUtil.clamp(unconstrainedVolts, -12.0, 12.0) / 12.0);
    if (unconstrainedSupplyAmpsPerMotor > supplyCurrentLimitAmps) {
      highSupplyDemandSeconds += TALON_PERIOD_SECONDS;
    } else {
      highSupplyDemandSeconds = 0.0;
    }
    double activeSupplyLimitAmps =
        highSupplyDemandSeconds >= supplyCurrentLowerTimeSeconds
            ? supplyCurrentLowerLimitAmps
            : supplyCurrentLimitAmps;
    // Supply current is approximately stator current times duty cycle. Iterate because reducing
    // stator current also changes the requested voltage and therefore duty cycle.
    for (int i = 0; i < 3; i++) {
      double voltsPerMotor =
          currentPerMotorAmps * gearbox.rOhms * ShooterConstants.kSimMotorCount + backEmfVolts;
      double supplyAmpsPerMotor =
          Math.abs(currentPerMotorAmps * MathUtil.clamp(voltsPerMotor, -12.0, 12.0) / 12.0);
      if (supplyAmpsPerMotor > activeSupplyLimitAmps) {
        currentPerMotorAmps *= activeSupplyLimitAmps / supplyAmpsPerMotor;
      }
    }
    double totalCurrentAmps = currentPerMotorAmps * ShooterConstants.kSimMotorCount;
    peakAppliedCurrentPerMotorAmps =
        Math.max(peakAppliedCurrentPerMotorAmps, Math.abs(currentPerMotorAmps));
    lastLoopPeakAppliedCurrentPerMotorAmps =
        Math.max(lastLoopPeakAppliedCurrentPerMotorAmps, Math.abs(currentPerMotorAmps));
    double requestedVolts =
        totalCurrentAmps * gearbox.rOhms + backEmfVolts;
    drumSim.setInputVoltage(MathUtil.clamp(requestedVolts, -12.0, 12.0));
    drumSim.update(TALON_PERIOD_SECONDS);
    previousErrorRps = errorRps;

    if (feeding && running) {
      fuelAccumulator += ShooterConstants.kFuelPerSecond * TALON_PERIOD_SECONDS;
      while (fuelAccumulator >= 1.0) {
        applyFuelEnergyLoss();
        fuelAccumulator -= 1.0;
      }
    }

    if (waitingForRecovery) {
      if (Math.abs(getMotorVelocityRps() - preImpactMotorRps) / motorToDrumRatio
          <= ShooterConstants.kSimRecoveryToleranceDrumRps) {
        recoveryInToleranceSeconds += TALON_PERIOD_SECONDS;
        if (recoveryInToleranceSeconds >= RECOVERY_SETTLE_TIME_SECONDS) {
          lastRecoverySeconds =
              elapsedSeconds
                  - lastImpactTimestampSeconds
                  - RECOVERY_SETTLE_TIME_SECONDS
                  + TALON_PERIOD_SECONDS;
          waitingForRecovery = false;
        }
      } else {
        recoveryInToleranceSeconds = 0.0;
      }
    }

  }

  public void setFeeding(boolean feeding) {
    this.feeding = feeding;
    if (!feeding) {
      fuelAccumulator = 0.0;
    }
  }

  /** Returns motor-shaft speed, matching the Talon velocity units and 85 rps setpoint. */
  public double getMotorVelocityRps() {
    return Units.radiansToRotations(drumSim.getAngularVelocityRadPerSec())
        * motorToDrumRatio;
  }

  public double getLastFuelEnergyJoules() {
    return lastFuelEnergyJoules;
  }

  public double getLastSpeedDropRps() {
    return lastSpeedDropRps;
  }

  public double getPreImpactMotorRps() {
    return preImpactMotorRps;
  }

  public double getLastRecoverySeconds() {
    return lastRecoverySeconds;
  }

  public boolean isWaitingForRecovery() {
    return waitingForRecovery;
  }

  public void resetCurrentPeaks() {
    peakRequestedCurrentPerMotorAmps = 0.0;
    peakAppliedCurrentPerMotorAmps = 0.0;
  }

  public double getPeakRequestedCurrentPerMotorAmps() {
    return peakRequestedCurrentPerMotorAmps;
  }

  public double getPeakAppliedCurrentPerMotorAmps() {
    return peakAppliedCurrentPerMotorAmps;
  }

  /** Peak simulated per-motor torque current during the most recent 20 ms robot loop. */
  public double getLastLoopPeakAppliedCurrentPerMotorAmps() {
    return lastLoopPeakAppliedCurrentPerMotorAmps;
  }

  private void applyFuelEnergyLoss() {
    preImpactMotorRps = getMotorVelocityRps();
    double drumOmegaRadPerSec = drumSim.getAngularVelocityRadPerSec();
    double drumSurfaceSpeed =
        Math.abs(drumOmegaRadPerSec) * ShooterConstants.kDrumRadiusMeters;
    double fuelCenterSpeed = drumSurfaceSpeed / 2.0;
    double fuelRadius = ShooterConstants.kFuelDiameterMeters / 2.0;
    double fuelOmegaRadPerSec = fuelCenterSpeed / fuelRadius;
    double fuelMoi =
        ShooterConstants.kFuelMoiFactor
            * ShooterConstants.kFuelMassKg
            * fuelRadius
            * fuelRadius;
    lastFuelEnergyJoules =
        0.5 * ShooterConstants.kFuelMassKg * fuelCenterSpeed * fuelCenterSpeed
            + 0.5 * fuelMoi * fuelOmegaRadPerSec * fuelOmegaRadPerSec;
    lastDrumEnergyLossJoules = lastFuelEnergyJoules / shootingEfficiency;

    double energyBefore =
        0.5
            * ShooterConstants.kDrumMoiKgMetersSquared
            * drumOmegaRadPerSec
            * drumOmegaRadPerSec;
    double omegaAfter =
        Math.copySign(
            Math.sqrt(
                2.0
                    * Math.max(0.0, energyBefore - lastDrumEnergyLossJoules)
                    / ShooterConstants.kDrumMoiKgMetersSquared),
            drumOmegaRadPerSec);
    lastSpeedDropRps =
        Units.radiansToRotations(Math.abs(drumOmegaRadPerSec - omegaAfter))
            * motorToDrumRatio;
    drumSim.setState(drumSim.getAngularPositionRad(), omegaAfter);
    lastImpactTimestampSeconds = elapsedSeconds;
    waitingForRecovery = true;
    recoveryInToleranceSeconds = 0.0;
  }
}
