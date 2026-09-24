// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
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
    public static final Transform3d kRobotToCamera =
        new Transform3d(
            new Translation3d(
                Units.inchesToMeters(11.0), Units.inchesToMeters(1.0), Units.inchesToMeters(8.5)),
            new Rotation3d(0.0, Units.degreesToRadians(20.0), 0.0)); // Fixed unit conversion & pitch rotation axis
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
