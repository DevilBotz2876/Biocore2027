package frc.robot.commands.common.motor;

import frc.robot.subsystems.interfaces.Motor;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;

public class MotorBringUpCommand extends Command {
  Motor motor;
  DoubleSupplier voltage;
  double currentVoltage;

  public MotorBringUpCommand(Motor motor, DoubleSupplier voltage) {
    this.motor = motor;
    this.voltage = voltage;

    addRequirements((Subsystem) motor);
  }

  @Override
  public void initialize() {
    currentVoltage = 0;
  }

  @Override
  public void execute() {
    currentVoltage += voltage.getAsDouble() / 10;
    motor.runVoltage(currentVoltage);
  }
}
