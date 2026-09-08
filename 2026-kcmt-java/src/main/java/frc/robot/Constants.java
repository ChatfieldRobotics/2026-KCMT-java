// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static java.lang.Math.PI;

import java.util.List;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;
//import edu.wpi.first.wpilibj.RobotBase;

public final class Constants {
  
  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
  
  public static Mode currentMode = Mode.SIM;

  
  
  public static class CanConstants {
    public static final int kPigeonId = 0;
    public static final int kRightHopperMotor = 1;
    public static final int kLeftHopperMotor = 3;
    public static final int kUpperRollerMotor = 5;
    public static final int kLowerRollerMotor = 7;
    public static final int kConveyorMotor = 9;
    public static final int kTriggerMotor = 10;
    public static final int kRightIntakeMotor = 11;
    public static final int kLeftIntakeMotor = 12;
  }

  public static class ShooterConstants {
    public static final double kAdvancementMotorRps = -90;
    public static final double kConveyorMotorRps = -90;
    public static final double kMinimumAcceptableClosedLoopError = 1;
  }

  public static class NeoMotorConstants {
    public static final int kFreeSpeedRpm = 5676;
  }

  public static class DriveConstants {
    public static final double kMaxSpeedMetersPerSecond = 17.5; 
    public static final double kMaxAngularSpeed = 7.0 * PI;
    public static final double kSlowModeSpeedPercentage = 0.3;

    public static final double kTrackWidth = 0.5969;
    public static final double kWheelBase = 0.5969;

    public static final List<Translation2d> kWheelTranslations =
        List.of(
            new Translation2d(kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));
    
    public static final SwerveDriveKinematics kDriveKinematics =
        new SwerveDriveKinematics(
            kWheelTranslations.get(0),
            kWheelTranslations.get(1),
            kWheelTranslations.get(2),
            kWheelTranslations.get(3));

    public static final double kFrontLeftAngularOffset = -PI / 2;
    public static final double kFrontRightAngularOffset = 0;
    public static final double kBackLeftAngularOffset = PI;
    public static final double kBackRightAngularOffset = PI / 2;

    public static final int kFrontLeftDrivingId = 2;
    public static final int kFrontRightDrivingId = 4;
    public static final int kBackLeftDrivingId = 6;
    public static final int kBackRightDrivingId = 8;

    public static final boolean kGyroReversed = false;
    public static final double kXDuration = 0.25;
  }

  public static class ModuleConstants {
    public static final int kDrivingMotorPinionTeeth = 12;
    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60.0;
    public static final double kWheelDiameterMeters = 0.0753;
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * PI;

    public static final double kDrivingMotorReduction = (45.0 * 22.0) / (kDrivingMotorPinionTeeth * 15.0);

    public static final double kDriveWheelFreeSpeedRps =
        (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters) / kDrivingMotorReduction;
  }

  public static class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.05;
  }

  public static class VisionConstants {
    public static final Transform3d kRobotToCamera =
        new Transform3d(
            new Translation3d(
                Units.inchesToMeters(11.0), Units.inchesToMeters(1.0), Units.inchesToMeters(8.5)),
            new Rotation3d(0.0, Units.degreesToRadians(20.0), 0.0)); // Fixed unit conversion & pitch rotation axis
  }

  public static class HopperConstants {
    public static final double kExtendedPosition = 15.5;
    public static final double kRetractedPosition = 0.0;
    public static final double kIntakeSpeed = -0.9;
  }

  public static class FieldConstants {
    //To be translated
  }

  public static class AutoConstants {
    //To be translated 
  }
}