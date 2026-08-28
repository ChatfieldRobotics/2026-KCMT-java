package frc.robot;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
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
}