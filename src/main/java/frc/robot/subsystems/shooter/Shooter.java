package frc.robot.subsystems.shooter;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.ShooterConstants;
import net.calicoctl.bulldoglib.control.BulldogSparkFlex;

public class Shooter extends SubsystemBase {

  // Ian's library motors
  private final BulldogSparkFlex shooterRightMotor;
  private final BulldogSparkFlex shooterLeftMotor;

  public Shooter() {

    // sets the right motor to
    // have an ID of 10,
    // have the logged values under shooterRight in advantageScope,
    // have a basic SparkFlex config,
    // be brushless,
    // not have and absolute encoder,
    // and be on the global tuningMode constant
    shooterRightMotor =
        new BulldogSparkFlex(
                ShooterConstants.rightMotorID,
                "shooterRight",
                new SparkFlexConfig(),
                MotorType.kBrushless,
                false,
                Constants.tuningMode)
            .withBrakeMode(false);

    // sets the right motor to
    // have an ID of 11,
    // have the logged values under shooterRight in advantageScope,
    // have a basic SparkFlex config,
    // be brushless,
    // not have and absolute encoder,
    // be on the global tuningMode constant,
    // and to go in the opposite direction of shooterRightMotor
    shooterLeftMotor =
        new BulldogSparkFlex(
                ShooterConstants.leftMotorID,
                "shooterLeft",
                new SparkFlexConfig(),
                MotorType.kBrushless,
                false,
                Constants.tuningMode)
            .withLeader(shooterRightMotor, true)
            .withBrakeMode(false);
  }

  /** stops the wheel motors */
  public void stopWheelMotors() {
    shooterRightMotor.stop();
  }

  /**
   * sets the wheel motors to the given percent speed
   *
   * @param speed
   */
  public void setWheelMotors(double speed) {
    shooterRightMotor.set(speed);
  }
}
