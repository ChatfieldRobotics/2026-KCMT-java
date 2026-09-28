package frc.robot;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
public final class Configs {
    private static void applyDefaultCurrentLimits(TalonFXConfiguration config) {
        config.CurrentLimits.StatorCurrentLimit = 120;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 70;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLowerLimit = 40;
        config.CurrentLimits.SupplyCurrentLowerTime = 1.0;
        config.TorqueCurrent.PeakForwardTorqueCurrent = 800;
        config.TorqueCurrent.PeakReverseTorqueCurrent = -800;
    }

    public static final class IntakePivotConfigs {
        //Update this for IntakePivotSubsystem
        public static final TalonFXConfiguration intakePivotMotorConfig = new TalonFXConfiguration();
        public static final Slot0Configs intakePivotSlot0 = intakePivotMotorConfig.Slot0;
        public static final MotionMagicConfigs motionMagicConfigs = intakePivotMotorConfig.MotionMagic;
        public static final TalonFXConfiguration intakeMotorConfig = new TalonFXConfiguration();



        static {
            applyDefaultCurrentLimits(intakeMotorConfig);
            applyDefaultCurrentLimits(intakePivotMotorConfig);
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
            intakePivotSlot0.kP = 1000.0;
            intakePivotSlot0.kI = 0.0;
            intakePivotSlot0.kD = 100.0;

            motionMagicConfigs.MotionMagicCruiseVelocity = 2.0;
            motionMagicConfigs.MotionMagicAcceleration = 30.0;
            motionMagicConfigs.MotionMagicJerk = 300.0;

        }
    
    }
    public static final class ShooterConfigs {
        public static final TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        public static final Slot0Configs shooterSlot0 = rollerConfig.Slot0;

        static {
            applyDefaultCurrentLimits(rollerConfig);
            rollerConfig.CurrentLimits.SupplyCurrentLimit =
                Constants.ShooterConstants.kSupplyCurrentLimitAmps;
            rollerConfig.CurrentLimits.SupplyCurrentLowerLimit =
                Constants.ShooterConstants.kSupplyCurrentLowerLimitAmps;
            rollerConfig.CurrentLimits.SupplyCurrentLowerTime =
                Constants.ShooterConstants.kSupplyCurrentLowerTimeSeconds;
            rollerConfig.CurrentLimits.StatorCurrentLimit =
                Constants.ShooterConstants.kStatorCurrentLimitAmps;
            // CTRE Phoenix 6 TorqueCurrentFOC flywheel example starting gains.
            shooterSlot0.kS = 4;
            shooterSlot0.kV = 0.012;
            shooterSlot0.kA = 0.0;
            // Starting gain for the 41:24 shooter with non-ideal fuel energy transfer. Adjustable
            // live from SmartDashboard for real-robot validation.
            shooterSlot0.kP = 200;
            shooterSlot0.kI = 0.0;
            shooterSlot0.kD = 0.0;
        }
    }

    public static final class ConveyorConfigs {
        public static final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        static {
            applyDefaultCurrentLimits(motorConfig);
        }
    }
}
