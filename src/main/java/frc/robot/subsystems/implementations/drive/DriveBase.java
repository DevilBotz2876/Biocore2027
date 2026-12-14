package frc.robot.subsystems.implementations.drive;

import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.subsystems.interfaces.Drive;

public class DriveBase extends SubsystemBase implements Drive {
  public static class Constants {
    public static double rotatePidErrorInDegrees = 2.0;
    public static double pidSettlingTimeInSeconds = 0.1;
  }

  public DriveBase(String name) {
    setName("Drive[" + name + "]");
  }

  @Override
  public void runVelocity(ChassisVelocities velocity) {}

  @Override
  public double getMaxLinearSpeed() {
    return 0;
  }

  @Override
  public double getMaxAngularSpeed() {
    return 0;
  }

  @Override
  public Command resetFieldCentricHeading() {
    return Commands.none();
  }

  @Override
  public void periodic() {
      Telemetry.log(getName(), this);
  }
}
