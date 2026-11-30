package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.PivotConstants;
import net.calicoctl.bulldoglib.control.BulldogTalonFX;

public class Pivot extends SubsystemBase {

  private final BulldogTalonFX pivotMotor1;

  private final TalonFXConfiguration config;

  public Pivot() {

    config = new TalonFXConfiguration();

    config.Slot0.kP = PivotConstants.kP;
    config.Slot0.kI = PivotConstants.kI;
    config.Slot0.kD = PivotConstants.kD;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    pivotMotor1 = new BulldogTalonFX(PivotConstants.pivotMotorID, "pivotMotor", config, true);

    pivotMotor1.resetPosition(0);
  }

  public void stopMotor() {
    pivotMotor1.stop();
  }

  public void setPosition(Angle angle) {
    pivotMotor1.setControl(new PositionVoltage(angle.in(Units.Rotations)));
  }

  public void setMotor(double speed) {
    pivotMotor1.set(speed);
  }
}
