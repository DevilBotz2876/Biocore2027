package frc.robot.commands.common.drive;

import frc.robot.Constants;
import frc.robot.subsystems.interfaces.Drive;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public class DriveToPositionX extends Command {
  Drive drive;
  DoubleSupplier distanceMeters;
  Pose2d targetPose;

  public DriveToPositionX(Drive drive, DoubleSupplier distanceMeters) {
    this.drive = drive;
    this.distanceMeters = distanceMeters;
    addRequirements((Subsystem) drive);
  }

  @Override
  public void initialize() {
    System.out.println("  START: " + this.getClass().getSimpleName());
    double d = this.distanceMeters.getAsDouble();
    targetPose = drive.getPose().transformBy(new Transform2d(d, 0, new Rotation2d()));
  }

  @Override
  public void execute() {

    drive.runVelocity(
        new ChassisVelocities(
            Math.signum(distanceMeters.getAsDouble()) * (drive.getMaxLinearSpeed()), 0, 0));
  }

  @Override
  public boolean isFinished() {
    // double currentX = drive.getPose().getX();

    // double targetX = targetPose.getX();
    double distanceLeft =
        new Translation2d().getDistance(drive.getPose().relativeTo(targetPose).getTranslation());
    System.out.println("Distance Away: " + distanceLeft);
    return Math.abs(distanceLeft) <= 0.2;
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted) {
      System.err.println("INTERRUPTED: " + this.getClass().getSimpleName());
    }

    drive.runVelocity(new ChassisVelocities());
    if (Constants.debugCommands) {
      System.out.println("  END: " + this.getClass().getSimpleName());
    }
  }
}
