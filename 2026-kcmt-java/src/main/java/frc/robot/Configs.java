package frc.robot;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.signals.MotorArrangementValue;
import com.revrobotics.spark.FeedbackSensor;

//import com.ctre.phoenix6.configs.TalonFXSConfiguration;
//import com.ctre.phoenix6.configs.TalonFXSConfiguration;

import frc.robot.Constants.ModuleConstants;

public final class Configs {
    public static final class DriveConfigs {
            public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();
            public static final SparkMaxConfig turningConfig = new SparkMaxConfig();

            static {
                double drivingFactor = 
                    ModuleConstants.kWheelDiameterMeters * Math.PI / ModuleConstants.kDrivingMotorReduction;

                double turningFactor = 2 * Math.PI;
                double drivingVelocityFeedForward = 1 / ModuleConstants.kDriveWheelFreeSpeedRps;

                drivingConfig.idleMode(IdleMode.kCoast).smartCurrentLimit(50);
                drivingConfig
                    .encoder
                    .positionConversionFactor(drivingFactor)
                    .velocityConversionFactor(drivingFactor / 60.0);
                drivingConfig
                    .closedLoop
                    .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                    .pid(0.04, 0, 0)
                    .velocityFF(drivingVelocityFeedForward)
                    .outputRange(-1, 1);

                turningConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(20);
                turningConfig
                    .absoluteEncoder
                    .inverted(true)
                    .positionConversionFactor(turningFactor)
                    .velocityConversionFactor(turningFactor / 60.0);
                turningConfig
                    .closedLoop
                    .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
                    .pid(1, 0, 0)
                    .outputRange(-1, 1)
                    .positionWrappingEnabled(true)
                    .positionWrappingInputRange(0, turningFactor);
                
            }
    
    }
    public static final class IntakePivotConfigs {
        //Update this for IntakePivotSubsystem
        public static final TalonFXSConfiguration intakePivotMotorConfig = new TalonFXSConfiguration();
        public static final Slot0Configs intakePivotSlot0 = intakePivotMotorConfig.Slot0;
        public static final MotionMagicConfigs motionMagicConfigs = intakePivotMotorConfig.MotionMagic;
        public static final CurrentLimitsConfigs limitConfigs = intakePivotMotorConfig.CurrentLimits;
        public static final TalonFXConfiguration intakeMotorConfig = new TalonFXConfiguration();
        public static final Slot0Configs intakeSlot0 = intakeMotorConfig.Slot0;
        public static final CurrentLimitsConfigs intakeCurrentLimits = intakeMotorConfig.CurrentLimits;



        static {
            intakePivotMotorConfig.Commutation.MotorArrangement = MotorArrangementValue.Minion_JST;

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

