// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
  public static final boolean tuningMode = false;
  public static final double loopPeriodSecs = 0.02;

  public static boolean disableHAL = false;

  public void disableHAL() {
    disableHAL = true;
  }

  public static final Translation2d centerField =
      new Translation2d(Units.inchesToMeters(651.22) / 2, Units.inchesToMeters(317.69) / 2);

  public static final Pose2d blueHub =
      new Pose2d(Units.inchesToMeters(182.11), Units.inchesToMeters(158.84), new Rotation2d());
  public static final Pose2d redHub = blueHub.rotateAround(centerField, new Rotation2d(Math.PI));

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final class IntakeConstants {

    public static final int IntakeMotorID = 12;
  }

  public static final class PivotConstants {

    public static final int pivotMotorID = 9;

    public static final double kP = 40;
    public static final double kI = 0;
    public static final double kD = 0.02;

    public static final double pivotGearRatio = 125;
    public static final Angle intakeCellAngle = edu.wpi.first.units.Units.Rotations.of(0.18);
    public static final Angle intakeShellAngle = edu.wpi.first.units.Units.Rotations.of(0.2);

    public static final Angle extakeAngle = edu.wpi.first.units.Units.Rotations.of(0);
  }

  public static final class ShooterConstants {

    public static final int rightMotorID = 10;
    public static final int leftMotorID = 11;

    public static final double intakeSpeed = -0.3;
    public static final double extakeSpeed = 0.3;
  }
}
