package frc.robot.commands.common.arm;

import org.wpilib.math.util.MathUtil;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import frc.robot.subsystems.interfaces.Arm;
import java.util.function.DoubleSupplier;

public class ArmCommand extends Command {
  Arm arm;
  DoubleSupplier speed;
  double targetPosition;

  /**
   * Sets a arm to it's current position in degrees and incremnts by a speed * the arm max velocity
   * / 50 each cycle. This command does not end without being interupted.
   *
   * @param arm
   * @param speed A double between -1 and 1
   */
  public ArmCommand(Arm arm, DoubleSupplier speed) {
    this.arm = arm;
    this.speed = speed;

    addRequirements((Subsystem) arm);
  }

  @Override
  public void initialize() {
    targetPosition = arm.getCurrentAngle();
  }

  @Override
  public void execute() {
    double currentSpeed = speed.getAsDouble();
    if (0 != currentSpeed) {
      targetPosition += currentSpeed * arm.getSettings().maxVelocityInDegreesPerSecond / 50;
      targetPosition =
          Math.clamp(
              targetPosition,
              arm.getSettings().minAngleInDegrees,
              arm.getSettings().maxAngleInDegrees);

      arm.setTargetAngle(targetPosition);
    }
  }
}
