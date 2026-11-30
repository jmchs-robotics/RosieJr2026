package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.PivotConstants;

public class Pivot extends SubsystemBase {

  private final TalonFX pivotMotor1;

  private final TalonFXConfiguration config;

  public Pivot() {

    pivotMotor1 = new TalonFX(PivotConstants.pivotMotorID);


      config = new TalonFXConfiguration();

      config.Slot0.kP = PivotConstants.kP;
      config.Slot0.kI = PivotConstants.kI;
      config.Slot0.kD = PivotConstants.kD;
  }



  public void stopMotor() {
    pivotMotor1.stopMotor();
  }

  public void setPosition(Angle angle) {
    pivotMotor1.setControl(new PositionVoltage(angle.in(Units.Rotations)));
  }
}
