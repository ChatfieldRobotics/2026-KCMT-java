// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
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

  
  
  public static class CanConstants {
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

  public static class ShooterConstants {
    public static final double kAdvancementMotorRps = -90;
    public static final double kConveyorMotorRps = -90;
    public static final double kMinimumAcceptableClosedLoopError = 1;
  }

  public static class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.05;
  }

  public static class VisionConstants {
    public static final AprilTagFieldLayout APRIL_TAG_LAYOUT =
        AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

    // These must exactly match the unique nicknames configured in PhotonVision.
    public static final String SHOOTER_CAMERA_NAME = "shooterCam";
    public static final String LEFT_CAMERA_NAME = "leftCam";
    public static final String RIGHT_CAMERA_NAME = "rightCam";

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

    // Noise at one meter with one visible tag. Distance and tag count scale these automatically.
    public static final double LINEAR_STD_DEV_BASELINE_METERS = 0.02;
    public static final double ANGULAR_STD_DEV_BASELINE_RADIANS = 0.06;
    public static final double[] CAMERA_STD_DEV_FACTORS = {1.0, 1.0, 1.0};
  }

  public static class intakePivotConstants {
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
