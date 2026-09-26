package frc.robot;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
public final class Configs {
    public static final class IntakePivotConfigs {
        //Update this for IntakePivotSubsystem
        public static final TalonFXConfiguration intakePivotMotorConfig = new TalonFXConfiguration();
        public static final Slot0Configs intakePivotSlot0 = intakePivotMotorConfig.Slot0;
        public static final MotionMagicConfigs motionMagicConfigs = intakePivotMotorConfig.MotionMagic;
        public static final TalonFXConfiguration intakeMotorConfig = new TalonFXConfiguration();
        public static final Slot0Configs intakeSlot0 = intakeMotorConfig.Slot0;



        static {
            intakePivotMotorConfig.Feedback.SensorToMechanismRatio =
                Constants.IntakeConstants.kPivotGearRatio;
            intakePivotSlot0.GravityType = GravityTypeValue.Arm_Cosine;
            intakePivotSlot0.kG = 21.0;
            intakePivotSlot0.kS = 3.5;
            intakePivotSlot0.kP = 3700.0;
            intakePivotSlot0.kI = 0.0;
            intakePivotSlot0.kD = 300.0;

            motionMagicConfigs.MotionMagicCruiseVelocity = 0.5;
            motionMagicConfigs.MotionMagicAcceleration = 1.0;
            motionMagicConfigs.MotionMagicJerk = 10.0;

            intakeSlot0.kS = 0.18;
            intakeSlot0.kV = 0.121;
            intakeSlot0.kP = 0.05;
            intakeSlot0.kI = 0.01;
            intakeSlot0.kD = 0.002;

        }
    
    }
    public static final class ShooterConfigs {
        public static final TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        public static final Slot0Configs shooterSlot0 = rollerConfig.Slot0;

        static {
            // CTRE Phoenix 6 TorqueCurrentFOC flywheel example starting gains.
            shooterSlot0.kS = 4;
            shooterSlot0.kV = 0.012;
            shooterSlot0.kP = 10;
            shooterSlot0.kI = 0.0;
            shooterSlot0.kD = 0.0;
            rollerConfig.TorqueCurrent.PeakForwardTorqueCurrent = 200;
            rollerConfig.TorqueCurrent.PeakReverseTorqueCurrent = -200;
            rollerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
            rollerConfig.CurrentLimits.SupplyCurrentLimit = 100;
            rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
            rollerConfig.CurrentLimits.StatorCurrentLimit = 150;
        }
    }

    public static final class ConveyorConfigs {
        public static final TalonFXConfiguration motorConfig = new TalonFXConfiguration();
        public static final Slot0Configs slot0 = motorConfig.Slot0;

        static {
            slot0.kS = 0.18;
            slot0.kV = 0.121;
            slot0.kP = 0.05;
            slot0.kI = 0.01;
            slot0.kD = 0.002;
        }
    }
}

