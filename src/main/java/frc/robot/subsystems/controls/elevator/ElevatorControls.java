package frc.robot.subsystems.controls.elevator;

import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.CommandXboxController;
import frc.robot.commands.common.elevator.ElevatorCommand;
import frc.robot.commands.common.elevator.ElevatorToPosition;
import frc.robot.commands.common.motor.MotorAutoResetEncoderCommand;
import frc.robot.commands.common.motor.MotorAutoResetEncoderCommand.MotorAutoResetEncoderSettings;
import frc.robot.commands.common.motor.MotorBringUpCommand;
import frc.robot.subsystems.interfaces.Elevator;
import frc.robot.subsystems.interfaces.Motor;

public class ElevatorControls {
  public static class Constants {
    public static MotorAutoResetEncoderSettings autoZeroSettings =
        new MotorAutoResetEncoderSettings();
  }

  // UP POV = Up elevator
  // DOWN POV = Down elevator
  public static void setupController(Elevator elevator, CommandXboxController controller) {
    SubsystemBase subsystem = (SubsystemBase) elevator;
    subsystem.setDefaultCommand(
        // Override controller if new setupController. need to be fixed
        new MotorBringUpCommand(
        (Motor) elevator,
        // new ElevatorCommand(
        //     elevator,
            () -> {
              if (controller.dpadRight().getAsBoolean()) {
                return 1;
              } else if (controller.dpadLeft().getAsBoolean()) {
                return -1;
              }
              return 0.0;
            }));

    /* Add Auto Zero */
    Command autoCalibrateCommand =
        new MotorAutoResetEncoderCommand((Motor) elevator, Constants.autoZeroSettings);
    Tunables.publish(
        subsystem.getName() + "/Commands/Auto Calibrate Elevator", autoCalibrateCommand);

    Tunables.publish(
        subsystem.getName() + "/Commands/Elevator To 0.3m\"",
        new ElevatorToPosition(elevator, () -> 0.30));
    Tunables.publish(
        subsystem.getName() + "/Commands/Elevator To 0.6m\"",
        new ElevatorToPosition(elevator, () -> 0.60));
    Tunables.publish(
        subsystem.getName() + "/Commands/Elevator To 0.8m\"",
        new ElevatorToPosition(elevator, () -> 0.80));
    Tunables.publish(
        subsystem.getName() + "/Commands/Elevator To 1.0m\"",
        new ElevatorToPosition(elevator, () -> 1.0));
    Tunables.publish(
        subsystem.getName() + "/Commands/Elevator To 1.2m\"",
        new ElevatorToPosition(elevator, () -> 1.2));
    Tunables.publish(
        subsystem.getName() + "/Commands/Elevator To 1.4m\"",
        new ElevatorToPosition(elevator, () -> 1.4));

    TunableDouble target = Tunables.addDouble(
        subsystem.getName() + "/Commands/Move To Position/Target", elevator.getCurrentHeight());
    Tunables.publish(
        subsystem.getName() + "/Commands/Move To Position/Move",
        new ElevatorToPosition(
            elevator,
            () -> target.get()
            ));
  }
}
