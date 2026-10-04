package frc.robot;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
public final class Configs {
    private static void applyCurrentLimits(
            TalonFXConfiguration config, double supplyAmps, double statorAmps) {
        config.CurrentLimits.StatorCurrentLimit = statorAmps;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = supplyAmps;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLowerLimit = supplyAmps;
        config.CurrentLimits.SupplyCurrentLowerTime =
            Constants.CurrentLimitConstants.kSupplyLowerTimeSeconds;
        config.TorqueCurrent.PeakForwardTorqueCurrent = statorAmps;
        config.TorqueCurrent.PeakReverseTorqueCurrent = -statorAmps;
    }

    public static final class IntakePivotConfigs {
        //Update this for IntakePivotSubsystem
        public static final TalonFXConfiguration intakePivotMotorConfig = new TalonFXConfiguration();
        public static final Slot0Configs intakePivotSlot0 = intakePivotMotorConfig.Slot0;
        public static final MotionMagicConfigs motionMagicConfigs = intakePivotMotorConfig.MotionMagic;
        public static final TalonFXConfiguration intakeMotorConfig = new TalonFXConfiguration();



        static {
            applyCurrentLimits(
                intakeMotorConfig,
                Constants.CurrentLimitConstants.IntakeRoller.kSupplyAmps,
                Constants.CurrentLimitConstants.IntakeRoller.kStatorAmps);
            applyCurrentLimits(
                intakePivotMotorConfig,
                Constants.CurrentLimitConstants.IntakePivot.kSupplyAmps,
                Constants.CurrentLimitConstants.IntakePivot.kStatorAmps);
            intakePivotMotorConfig.Feedback.SensorToMechanismRatio =
                Constants.IntakeConstants.kPivotGearRatio;
            intakePivotSlot0.GravityType = GravityTypeValue.Arm_Cosine;
            // The desired -115-degree phase is outside CTRE's +/-0.25 rotation offset range.
            // Adding 180 degrees and negating kG is mathematically equivalent.
            intakePivotSlot0.GravityArmPositionOffset = 65.0 / 360.0;
            // Onshape: 0.348 kg*m^2 about the pivot, 5.339 kg with COM 0.2294 m from
            // the pivot. One Kraken X60 FOC through the 44.64:1 reduction needs about 14 A
            // to hold the intake horizontal.
            intakePivotSlot0.kG = -14.0;
            intakePivotSlot0.kS = 3.5;
            intakePivotSlot0.kV = 0.0;
            intakePivotSlot0.kA = 2.5;
            intakePivotSlot0.kP = 3700;
            intakePivotSlot0.kI = 0.0;
            intakePivotSlot0.kD = 300;

            motionMagicConfigs.MotionMagicCruiseVelocity = 2.0;
            motionMagicConfigs.MotionMagicAcceleration = 10;
            motionMagicConfigs.MotionMagicJerk = 300.0;

        }
    
    }
    public static final class ShooterConfigs {
        public static final TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        public static final Slot0Configs shooterSlot0 = rollerConfig.Slot0;
        public static final Slot1Configs shooterSlot1 = rollerConfig.Slot1;

        static {
            applyCurrentLimits(
                rollerConfig,
                Constants.CurrentLimitConstants.Shooter.kSupplyAmps,
                Constants.CurrentLimitConstants.Shooter.kStatorAmps);

            // Team 5687's 2026 four-Kraken drum VelocityVoltage gains.
            shooterSlot0.kS = 0.2664;
            shooterSlot0.kV = 0.12;
            shooterSlot0.kA = 0.011385;
            shooterSlot0.kP = 0.5;
            shooterSlot0.kI = 0.05;
            shooterSlot0.kD = 0.0;

            // Preserve 5687's feedforward while increasing proportional recovery only when
            // feeding. At the modeled inertia, 1.2 V/RPS gives about 24 ms to recover 95%.
            shooterSlot1.kS = 0.2664;
            shooterSlot1.kV = 0.12;
            shooterSlot1.kA = 0.011385;
            shooterSlot1.kP = 1.2;
            shooterSlot1.kI = 0.05;
            shooterSlot1.kD = 0.0;
        }
    }

    public static final class ConveyorConfigs {
        public static final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        static {
            applyCurrentLimits(
                motorConfig,
                Constants.CurrentLimitConstants.Conveyor.kSupplyAmps,
                Constants.CurrentLimitConstants.Conveyor.kStatorAmps);
        }
    }
}
