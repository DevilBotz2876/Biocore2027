package frc.robot.subsystems.controls.arm;

import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.CommandXboxController;

import frc.robot.commands.common.arm.ArmToPosition;
import frc.robot.commands.common.motor.MotorAutoResetEncoderCommand;
import frc.robot.commands.common.motor.MotorAutoResetEncoderCommand.MotorAutoResetEncoderSettings;
import frc.robot.commands.common.motor.MotorBringUpCommand;
import frc.robot.subsystems.interfaces.Arm;
import frc.robot.subsystems.interfaces.Motor;

public class ArmControls {
  public static class Constants {
    public static MotorAutoResetEncoderSettings autoZeroSettings =
        new MotorAutoResetEncoderSettings();
  }

  // UP POV = Up Arm
  // DOWN POV = Down Arm
  public static void setupController(Arm arm, CommandXboxController controller) {
    SubsystemBase subsystem = (SubsystemBase) arm;
    subsystem.setDefaultCommand(
        // Override controller if new setupController. need to be fixed
        new MotorBringUpCommand(
        (Motor) arm,
            () -> {
              if (controller.dpadUp().getAsBoolean()) {
                return 1;
              } else if (controller.dpadDown().getAsBoolean()) {
                return -1;
              }
              return 0.0;
            }));

    /* Add Auto Zero */
    Command autoCalibrateCommand =
        new MotorAutoResetEncoderCommand((Motor) arm, Constants.autoZeroSettings);
    Tunables.publish(
        subsystem.getName() + "/Commands/Auto Calibrate Arm", autoCalibrateCommand);

    Tunables.publish(
        subsystem.getName() + "/Commands/Arm To 0.3m\"",
        new ArmToPosition(arm, () -> 0.30));
    Tunables.publish(
        subsystem.getName() + "/Commands/Arm To 0.6m\"",
        new ArmToPosition(arm, () -> 0.60));
    Tunables.publish(
        subsystem.getName() + "/Commands/Arm To 0.8m\"",
        new ArmToPosition(arm, () -> 0.80));
    Tunables.publish(
        subsystem.getName() + "/Commands/Arm To 1.0m\"",
        new ArmToPosition(arm, () -> 1.0));
    Tunables.publish(
        subsystem.getName() + "/Commands/Arm To 1.2m\"",
        new ArmToPosition(arm, () -> 1.2));
    Tunables.publish(
        subsystem.getName() + "/Commands/Arm To 1.4m\"",
        new ArmToPosition(arm, () -> 1.4));

    TunableDouble target = Tunables.addDouble(
        subsystem.getName() + "/Commands/Move To Position/Target", arm.getCurrentAngle());
    Tunables.publish(
        subsystem.getName() + "/Commands/Move To Position/Move",
        new ArmToPosition(
            arm,
            () -> target.get()
            ));
  }
}
