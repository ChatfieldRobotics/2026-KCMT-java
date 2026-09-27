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
            intakeMotorConfig.CurrentLimits.SupplyCurrentLimit = 100;
            intakeMotorConfig.CurrentLimits.StatorCurrentLimit = 140;
            intakePivotMotorConfig.Feedback.SensorToMechanismRatio =
                Constants.IntakeConstants.kPivotGearRatio;
            intakePivotSlot0.GravityType = GravityTypeValue.Arm_Cosine;
            intakePivotSlot0.kG = 21.0;
            intakePivotSlot0.kS = 3.5;
            intakePivotSlot0.kV = 0.0;
            intakePivotSlot0.kA = 0.0;
            intakePivotSlot0.kP = 3700.0;
            intakePivotSlot0.kI = 0.0;
            intakePivotSlot0.kD = 300.0;

            motionMagicConfigs.MotionMagicCruiseVelocity = 0.5;
            motionMagicConfigs.MotionMagicAcceleration = 1.0;
            motionMagicConfigs.MotionMagicJerk = 10.0;

        }
    
    }
    public static final class ShooterConfigs {
        public static final TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        public static final Slot0Configs shooterSlot0 = rollerConfig.Slot0;

        static {
            applyDefaultCurrentLimits(rollerConfig);
            rollerConfig.CurrentLimits.SupplyCurrentLimit = 100;
            rollerConfig.CurrentLimits.StatorCurrentLimit = 150;
            // CTRE Phoenix 6 TorqueCurrentFOC flywheel example starting gains.
            shooterSlot0.kS = 4;
            shooterSlot0.kV = 0.012;
            shooterSlot0.kP = 10;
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
