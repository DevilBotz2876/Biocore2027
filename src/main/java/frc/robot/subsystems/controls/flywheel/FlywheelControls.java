package frc.robot.subsystems.controls.flywheel;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.CommandXboxController;
import frc.robot.commands.common.flywheel.FlywheelCommand;
import frc.robot.subsystems.interfaces.Flywheel;

public class FlywheelControls {
  // Right Bumper = Increase Rotation CW
  // Left Bumper = Increase Rotation CCW
  public static void setupController(Flywheel motor, CommandXboxController controller) {
    SubsystemBase motorSubsystem = (SubsystemBase) motor;
    motorSubsystem.setDefaultCommand(
        // new MotorBringUpCommand(
        //     (Motor) motor,
        new FlywheelCommand(
            motor,
            () -> {
              if (controller.rightBumper().getAsBoolean()) {
                return 1.0;
              } else if (controller.leftBumper().getAsBoolean()) {
                return -1.0;
              }
              return 0.0;
            }));
  }
}
