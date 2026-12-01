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

  private final BulldogTalonFX pivotMotor;

  private final TalonFXConfiguration config;

  public Pivot() {

    config = new TalonFXConfiguration();

    config.Slot0.kP = PivotConstants.kP;
    config.Slot0.kI = PivotConstants.kI;
    config.Slot0.kD = PivotConstants.kD;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    config.Feedback.SensorToMechanismRatio = PivotConstants.pivotGearRatio;

    pivotMotor =
        new BulldogTalonFX(PivotConstants.pivotMotorID, "pivotMotor", config, Constants.tuningMode);

    pivotMotor.resetPosition(0);
  }

  public void stopMotor() {
    pivotMotor.stop();
  }

  public void setPosition(Angle angle) {
    pivotMotor.setControl(new PositionVoltage(angle.in(Units.Rotations)));
  }

  public void resetPosition() {
    pivotMotor.resetPosition(0);
  }

  public void setMotor(double speed) {
    pivotMotor.set(speed);
  }
}
