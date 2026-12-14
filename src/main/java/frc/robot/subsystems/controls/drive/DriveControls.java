package frc.robot.subsystems.controls.drive;

import org.wpilib.math.util.MathUtil;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.CommandXboxController;
import frc.robot.commands.common.drive.DriveCommand;
import frc.robot.subsystems.interfaces.Drive;

public class DriveControls {
  public static void setupController(Drive drive, CommandXboxController controller) {
    SubsystemBase driveSubsystem = (SubsystemBase) drive;
    driveSubsystem.setDefaultCommand(
        new DriveCommand(
            drive,
            () ->
                MathUtil.applyDeadband(
                    -controller.getLeftY() * (drive.isFieldOrientedDrive() ? 1 : -1),
                    0.05), // Robot Strafe Front/Back
            () ->
                MathUtil.applyDeadband(
                    -controller.getLeftX() * (drive.isFieldOrientedDrive() ? 1 : -1),
                    0.05), // Robot Strafe Left/Right
            () -> MathUtil.applyDeadband(-controller.getRightX(), 0.05))); // Robot Rotate
    /* Debug/Test Only:
     *    Back Button = Zero Pose
     *
     *    Start Button = Toggle Drive Orientation
     */
    controller
        .view()
        .and(controller.menu().negate())
        .onTrue(new InstantCommand(() -> drive.resetOdometry()));

    controller
        .menu()
        .onTrue(
            new InstantCommand(
                () ->
                    drive.setFieldOrientedDrive(
                        !drive.isFieldOrientedDrive()))); // Toggle Drive Orientation

    // Reset Field Centric Heading
    Tunables.publish(
        driveSubsystem.getName() + "/Reset Field Centric Heading",
        drive.resetFieldCentricHeading().onlyIf(() -> drive.isFieldOrientedDrive()));
  }
}
