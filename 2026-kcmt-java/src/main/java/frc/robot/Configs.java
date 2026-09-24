package frc.robot;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
public final class Configs {
    public static final class IntakePivotConfigs {
        //Update this for IntakePivotSubsystem
        public static final TalonFXConfiguration intakePivotMotorConfig = new TalonFXConfiguration();
        public static final Slot0Configs intakePivotSlot0 = intakePivotMotorConfig.Slot0;
        public static final MotionMagicConfigs motionMagicConfigs = intakePivotMotorConfig.MotionMagic;
        public static final CurrentLimitsConfigs limitConfigs = intakePivotMotorConfig.CurrentLimits;
        public static final TalonFXConfiguration intakeMotorConfig = new TalonFXConfiguration();
        public static final Slot0Configs intakeSlot0 = intakeMotorConfig.Slot0;
        public static final CurrentLimitsConfigs intakeCurrentLimits = intakeMotorConfig.CurrentLimits;



        static {
            intakePivotSlot0.kP = 0.65;
            intakePivotSlot0.kI = 0.15;
            intakePivotSlot0.kD = 0.0;

            motionMagicConfigs.MotionMagicCruiseVelocity = 1600;
            motionMagicConfigs.MotionMagicAcceleration = 2400;
            motionMagicConfigs.MotionMagicJerk = 3600;

            limitConfigs.StatorCurrentLimitEnable = true;
            limitConfigs.StatorCurrentLimit = 17.5;

            intakeSlot0.kP = 0.1;
            intakeSlot0.kI = 0.0;
            intakeSlot0.kD = 0.0;

            intakeCurrentLimits.StatorCurrentLimitEnable = true;
            intakeCurrentLimits.SupplyCurrentLimitEnable = true;

            intakeCurrentLimits.StatorCurrentLimit = 50;
            intakeCurrentLimits.SupplyCurrentLimit = 30;



        }
    
    }
    public static final class ShooterConfigs {
        public static final TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        public static final Slot0Configs intakeSlot0 = rollerConfig.Slot0;

        static {
            intakeSlot0.kS = 0.18;
            intakeSlot0.kV = 0.121;
            intakeSlot0.kP = 0.05;
            intakeSlot0.kI = 0.01;
            intakeSlot0.kD = 0.002;
        }
    }
}

