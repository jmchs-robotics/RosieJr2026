package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.PivotConstants;
import net.calicoctl.bulldoglib.control.BulldogTalonFX;

public class Pivot extends SubsystemBase {

  // Ian's library motors
  private final BulldogTalonFX pivotMotor;

  // config to apply our configuration we want on the motor to the motor
  private final TalonFXConfiguration config;

  public Pivot() {

    // sets config to be a basic TalonFXConfiguration to add all our configs to
    config = new TalonFXConfiguration();

    // adds PID to the config from the constants file
    config.Slot0.kP = PivotConstants.kP;
    config.Slot0.kI = PivotConstants.kI;
    config.Slot0.kD = PivotConstants.kD;

    // adds brake mode to the config
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    // adds the part that tells the motor to run counter-clockwise positive
    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    // adds the gear ratio on the robot from constants to the config
    config.Feedback.SensorToMechanismRatio = PivotConstants.pivotGearRatio;

    // sets the pivot motor to
    // have an ID of 9,
    // have a name in advantageScope of pivotMotor,
    // have the previously made config,
    // and be on the global tuningMode constant
    pivotMotor =
        new BulldogTalonFX(PivotConstants.pivotMotorID, "pivotMotor", config, Constants.tuningMode);

    // tells the pivot motor that it's current position is 0
    resetPosition();
  }

  /** stops the pivot motor */
  public void stopMotor() {
    pivotMotor.stop();
  }

  /**
   * tells the pivot motor to go the given angle in rotations
   *
   * @param angle
   */
  public void setPosition(Angle angle) {
    pivotMotor.setControl(new PositionVoltage(angle.in(Units.Rotations)));
  }

  /** tells the pivot motor that it's current position is 0 */
  public void resetPosition() {
    pivotMotor.resetPosition(0);
  }

  public double getPosition() {
    return pivotMotor.getMechanismPosition();
  }

  /**
   * sets thepivot motor to the given percent speed
   *
   * @param speed
   */
  public void setMotor(double speed) {
    pivotMotor.set(speed);
  }
}
