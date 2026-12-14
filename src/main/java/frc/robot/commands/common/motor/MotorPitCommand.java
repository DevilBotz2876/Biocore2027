package frc.robot.commands.common.motor;

import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import frc.robot.subsystems.interfaces.Motor;

public class MotorPitCommand extends Command {
  Motor motor;
  private final TunableDouble tunableVoltage;


  /**
   * Runs the motor at a designated voltage located in the table "Set volatg"
   * 
   * @param motor
   * @param key the table were the "Set Voltage" Command will be found
   */
  public MotorPitCommand(Motor motor, String key) {
    this.motor = motor;
    tunableVoltage = Tunables.addDouble(key, 0.0);

    addRequirements((Subsystem) motor);
  }

  @Override
  public void execute() {
    double voltage = tunableVoltage.get();
    motor.runVoltage(voltage);
  }

  @Override
  public void end(boolean interrupted) {
    motor.runVoltage(0);
  }
}
