package frc.robot.commands;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.shooter.Pivot;

public class PivotCommand extends Command {

  private final Pivot m_pivot;
  private final Angle angle;

  public PivotCommand(Pivot pivot, Angle angle) {

    m_pivot = pivot;
    addRequirements(m_pivot);

    this.angle = angle;
  }

  @Override
  public void execute() {
    m_pivot.setPosition(angle);
    // m_pivot.setMotor(0.3);
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    m_pivot.stopMotor();
  }
}
