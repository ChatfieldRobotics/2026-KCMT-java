// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;

public final class Constants {
  
  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
  
  public static Mode currentMode = RobotBase.isReal() ? Mode.REAL : Mode.SIM;

  
  
  public static class CANConstants {
    // Conveyor motors
    public static final int kFrontLeftFalcon = 9;
    public static final int kBackLeftFalcon = 10;
    public static final int kFrontRightFalcon = 11;
    public static final int kBackRightFalcon = 12;

    public static final int kIntakePivotKraken = 13;
    public static final int kLeftIntakeRoller = 14;
    public static final int kRightIntakeRoller = 15;

    public static final int kShooterBottomLeft = 16;
    public static final int kShooterTopLeft = 17;
    public static final int kShooterBottomRight = 18;
    public static final int kShooterTopRight = 19;

  }

  /** Constant current limits grouped by mechanism. */
  public static class CurrentLimitConstants {
    public static class IntakeRoller {
      public static final double kSupplyAmps = 50.0;
      public static final double kStatorAmps = 80.0;
    }

    public static class IntakePivot {
      public static final double kSupplyAmps = 40.0;
      public static final double kStatorAmps = 60.0;
    }

    public static class DriveMotor {
      public static final double kSupplyAmps = 40.0;
      public static final double kStatorAmps = 60.0;
      public static final double kAutoSupplyAmps = 70.0;
      public static final double kAutoSupplyLowerAmps = 40.0;
      public static final double kAutoStatorAmps = 120.0;
    }

    public static class TurnMotor {
      public static final double kSupplyAmps = 40.0;
      public static final double kStatorAmps = 60.0;
    }

    public static class Shooter {
      // A 40 A supply ceiling avoids clipping the aggressive firing-slot recovery response.
      public static final double kSupplyAmps = 40.0;
      public static final double kStatorAmps = 120.0;
    }

    public static class Conveyor {
      public static final double kSupplyAmps = 40.0;
      public static final double kStatorAmps = 60.0;
    }

    public static final double kSupplyLowerTimeSeconds = 1.0;
  }

  public static class ShooterConstants {
  
    public static final double kMinimumAcceptableClosedLoopErrorRps = 2;
    public static final double kMaximumAimErrorDegrees = 4.0;
    public static final double[] kHubShotDistancesMeters = {1.8, 2.5, 3.0, 3.5, 4.0};
    // Motor-side RPS defaults. Each point is 5 RPS slower than the previous shot table.
    public static final double[] kHubShotMotorRps = {-51.0, -55.0, -61.0, -64.5, -68.0}; // changedd from {-49.0, -53.0, -58.0, -61.5, -65.0};
    public static final double kAimMinimumFeedforwardErrorDegrees = 0.5;
    public static final double kAimMinimumOmegaRadPerSec = 0.35;
    public static final double kAimKp = 5.0;
    public static final double kAimKi = 0.0;
    public static final double kAimKd = 0.15;
    public static final double kIntakeAgitationDelaySeconds = 0.75;
    public static final double kIntakeClearDelaySeconds = 1.5;
    // Shooter physics simulation. A 52-tooth motor pulley drives a 24-tooth drum pulley; expressed
    // in WPILib's motor-rotations-per-mechanism-rotation convention.
    public static final int kSimMotorCount = 4;
    public static final double kMotorToDrumRatio = 41.0 / 24.0;
    public static final double kDrumRadiusMeters = Units.inchesToMeters(2.5);
    public static final double kDrumMoiKgMetersSquared =
        40.0 * 0.45359237 * Units.inchesToMeters(1.0) * Units.inchesToMeters(1.0);
    public static final double kFuelDiameterMeters = Units.inchesToMeters(5.91);
    public static final double kFuelMassKg = Units.lbsToKilograms(0.5);
    public static final double kFuelPerSecond = 30.0;
    // Fraction of drum energy loss that becomes fuel kinetic energy. Keep at 1.0 for the ideal
    // model; reduce as losses from compression, heat, sound, and slip are characterized.
    public static final double kSimShootingEfficiency = 1.0;
    // Uniform-sphere approximation. Under complete backspin, the fuel surface opposite the drum is
    // stationary, so center speed is half drum surface speed and omega = v / fuel radius.
    public static final double kFuelMoiFactor = 2.0 / 5.0;
    public static final double kSimRecoveryToleranceDrumRps = 0.1;
    public static final double kAutoShootSeconds = 2.0;
    public static final double kFirstAutoShootSeconds = 2.25;
    public static final double kMovingFeedTailSeconds = 0.2;
  }

  public static class ConveyorConstants {
    public static final double kConveyorVoltage = -12.0;
  }

  public static class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.05;
  }

  public static class VisionConstants {
    public static final AprilTagFieldLayout APRIL_TAG_LAYOUT =
        AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

    // These must exactly match the unique nicknames configured in PhotonVision.
    public static final String SHOOTER_CAMERA_NAME = "Front_AT";
    public static final String LEFT_CAMERA_NAME = "Left-Localizer";
    public static final String RIGHT_CAMERA_NAME = "Right-Localizer";

    // WPILib coordinates: +X forward, +Y left, +Z up.
    public static final Transform3d ROBOT_TO_SHOOTER_CAMERA =
        new Transform3d(
            Units.inchesToMeters(-13.3),
            0.0,
            Units.inchesToMeters(24.9),
            new Rotation3d(0.0, Units.degreesToRadians(-28.0), Math.PI));

    public static final Transform3d ROBOT_TO_LEFT_CAMERA =
        new Transform3d(
            Units.inchesToMeters(-1.407),
            Units.inchesToMeters(13.46),
            Units.inchesToMeters(20.86),
            new Rotation3d(0.0, Units.degreesToRadians(-20.0), Math.PI / 2.0));

    public static final Transform3d ROBOT_TO_RIGHT_CAMERA =
        new Transform3d(
            Units.inchesToMeters(-1.407),
            Units.inchesToMeters(-13.46),
            Units.inchesToMeters(20.86),
            new Rotation3d(0.0, Units.degreesToRadians(-20.0), -Math.PI / 2.0));

    // Reject geometrically implausible or ambiguous single-tag estimates.
    public static final double MAX_AMBIGUITY = 0.3;
    public static final double MAX_Z_ERROR_METERS = 0.75;

    // Conservative PhotonVision starting point between 1678's 0.3 m-per-meter translation
    // model and 6328's distance-squared/tag-count model. Repeated observations can still recover
    // from large disturbances without letting each individual frame shake the estimated pose.
    public static final double LINEAR_STD_DEV_BASELINE_METERS = 0.04;
    // Lets accepted vision observations correct a poorly zeroed gyro while scaling their heading
    // influence down with distance and up with tag count.
    public static final double ANGULAR_STD_DEV_BASELINE_RADIANS = 0.075;
    public static final double[] CAMERA_STD_DEV_FACTORS = {1.0, 1.0, 1.0};
  }

  public static class DriveConstants {
    // Snake follows a driver-controlled (and therefore discontinuous) heading target, so it uses
    // a softer proportional-only loop and a lower output cap than the fixed-target aim controller.
    public static final double kSnakeKp = 3.0;
    public static final double kSnakeKd = 0.0;
    public static final double kSnakeMaxAngularSpeedRadPerSec = 4.0;
    // Intake-side center of rotation, approximately 16 inches forward of robot center.
    public static final double kSnakePivotXMeters = 0.4;
  }

  public static class IntakeConstants {
    public static final double kPivotGearRatio = 15.5 / (125.0 / 360.0);
    // The retracted hard stop is zeroed before each match. Gravity feedforward uses a separate
    // Slot0 arm-position offset so the 115-degree extended pose is treated as horizontal.
    public static final double kExtendedPositionRotations = 0.33;
    public static final double kAgitationPositionRotations =
        kExtendedPositionRotations - 45.0 / 360.0;
    public static final double kRetractedPositionRotations = 0.0;
    // A tenth of a degree was tighter than the real mechanism can reliably settle, which could
    // leave the shooting agitation sequence waiting forever at its 45-degree target.
    public static final double kPivotPositionToleranceRotations = 2.0 / 360.0;
    public static final double kAssetPivotXMeters = 0.276371;
    public static final double kAssetPivotYMeters = 0.0;
    public static final double kAssetPivotZMeters = 0.1796;
    // Left is leader. Positive matches the tested physical directions from the right-leader setup.
    public static final double kRollerVoltage = 12;
  }

  public static class FieldConstants {
    public static final double kFieldLengthMeters = Units.inchesToMeters(651.2);
    public static final double kFieldWidthMeters = Units.inchesToMeters(317.7);
    public static final double kHubDistanceFromAllianceWallMeters = Units.inchesToMeters(158.6);

    public static final Translation2d kBlueHubCenter =
        new Translation2d(kHubDistanceFromAllianceWallMeters, kFieldWidthMeters / 2.0);
    public static final Translation2d kRedHubCenter =
        new Translation2d(
            VisionConstants.APRIL_TAG_LAYOUT.getTagPose(5).orElseThrow().getX(),
            VisionConstants.APRIL_TAG_LAYOUT.getTagPose(10).orElseThrow().getY());
  }

  public static class PassConstants {
    public static final double kCornerOffsetMeters = 1.0;
    public static final int kBlueTrenchTagNear = 17;
    public static final int kBlueTrenchTagFar = 28;
    public static final int kRedTrenchTagNear = 1;
    public static final int kRedTrenchTagFar = 7;
    // Tune these two distances; shooter speed follows the line between their RPS values.
    public static final double kMinDistanceMeters = 2.0;
    public static final double kMaxDistanceMeters = 8.0;
    public static final double kMinShooterRps = 50.0;
    public static final double kMaxShooterRps = 80.0;
  }

  public static class AutoConstants {
    //To be translated 
  }
}
