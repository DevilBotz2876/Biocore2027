package frc.robot.subsystems.controls.combination;

import frc.robot.subsystems.implementations.drive.DriveSwerveCTRE;
import frc.robot.subsystems.interfaces.Drive;
import java.util.Properties;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.CommandXboxController;

public class DriverControls {
  public static class DriverControlsSettings {
    /**
     * Creates a DriverControlsSettings and sets the varibles to equal the matching property value.
     *
     * @param properties The robot's proerties
     * @return DriverControlsSettings with values matching the Properties
     */
    public static DriverControlsSettings getDriverControlsSettings(Properties properties) {
      DriverControlsSettings settings = new DriverControlsSettings();
      // Set settings based on properties
      return settings;
    }
  }

  public static class DefenseControlsSettings {
    public double xLinearSpeed = 3.5;
    public double aLinearSpeed = 1.0;
    public double bLinearSpeed = 2.0;
    public double yLinearSpeed = 4.58;
    public double xAngularSpeed = 0.75;
    public double aAngularSpeed = 0.25;
    public double bAngularSpeed = 0.50;
    public double yAngularSpeed = 1.00;

    public static DefenseControlsSettings getDefenseControlsSettings(Properties properties) {
      DefenseControlsSettings settings = new DefenseControlsSettings();
      settings.xLinearSpeed =
          Double.parseDouble(properties.getProperty("driverControls.xLinearSpeed"));
      settings.xAngularSpeed =
          Double.parseDouble(properties.getProperty("driverControls.xAngularSpeed"));
      settings.yAngularSpeed =
          Double.parseDouble(properties.getProperty("driverControls.yAngularSpeed"));
      settings.yLinearSpeed =
          Double.parseDouble(properties.getProperty("driverControls.yLinearSpeed"));
      settings.aAngularSpeed =
          Double.parseDouble(properties.getProperty("driverControls.aAngularSpeed"));
      settings.aLinearSpeed =
          Double.parseDouble(properties.getProperty("driverControls.aLinearSpeed"));
      settings.bAngularSpeed =
          Double.parseDouble(properties.getProperty("driverControls.bAngularSpeed"));
      settings.bLinearSpeed =
          Double.parseDouble(properties.getProperty("driverControls.bLinearSpeed"));
      return settings;
    }
  }

  public static void setupMainController(
      CommandXboxController controller, DriverControlsSettings settings) {}

  public static void setupDefenseController(
      Drive drive, CommandXboxController controller, DefenseControlsSettings settings) {
    controller
        .x()
        .onTrue(
            new InstantCommand(() -> {
              ((DriveSwerveCTRE) drive).setDriveSpeedFactor(1);
            }));
    controller
        .y()
        .onTrue(
            new InstantCommand(() -> {
              ((DriveSwerveCTRE) drive).setDriveSpeedFactor(1.5);
            }));
    controller
        .a()
        .onTrue(
            new InstantCommand(() -> {
              ((DriveSwerveCTRE) drive).setDriveSpeedFactor(.5);
            }));
    controller
        .b()
        .onTrue(
            new InstantCommand(() -> {
              ((DriveSwerveCTRE) drive).setDriveSpeedFactor(.75);
            }));
  }

  public static void setupAssistController(
      CommandXboxController controller, DriverControlsSettings settings) {}

  //   private static void setupSmartDashboardVoltageControl(SubsystemBase motorSubsystem, Motor
  // motor) {
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at x Volts/Run -10.0 Volts",
  //         new MotorRunVoltageCommand((Motor) motor, () -> -10.0));
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at x Volts/Run -7.5 Volts",
  //         new MotorRunVoltageCommand((Motor) motor, () -> -7.5));
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at x Volts/Run -5 Volts",
  //         new MotorRunVoltageCommand((Motor) motor, () -> -5.0));
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at x Volts/Run -2.5 Volts",
  //         new MotorRunVoltageCommand((Motor) motor, () -> -2.5));
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at x Volts/Run 10.0 Volts",
  //         new MotorRunVoltageCommand((Motor) motor, () -> 10.0));
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at x Volts/Run 7.5 Volts",
  //         new MotorRunVoltageCommand((Motor) motor, () -> 7.5));
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at x Volts/Run 5 Volts",
  //         new MotorRunVoltageCommand((Motor) motor, () -> 5.0));
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at x Volts/Run 2.5 Volts",
  //         new MotorRunVoltageCommand((Motor) motor, () -> 2.5));
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at set Voltage",
  //         new MotorPitCommand((Motor) motor, motorSubsystem.getName() + "/Commands/Set
  // Voltage"));
  //     SmartDashboard.putData(
  //         motorSubsystem.getName() + "/Commands/Run at x Volts/Run 0 Volts",
  //         new MotorRunVoltageCommand((Motor) motor, () -> 0));
  //   }

  //   private static void setupSmartDashboardSpeedControl(
  //       SubsystemBase flywheelSubsystem, Flywheel flywheel) {

  //     SmartDashboard.putNumber(flywheelSubsystem.getName() + "/Commands/Set Speed", 0.0);
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at set RPM",
  //         new FlywheelToVelocity(
  //             flywheel,
  //             () ->
  //                 SmartDashboard.getNumber(
  //                     flywheelSubsystem.getName() + "/Commands/Set Speed", 0.0)));
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at x RPMs/Run -1000 RPM",
  //         new FlywheelToVelocity(flywheel, () -> -1000.0));
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at x RPMs/Run -2000 RPM",
  //         new FlywheelToVelocity(flywheel, () -> -2000.0));
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at x RPMs/Run -4000 RPM",
  //         new FlywheelToVelocity(flywheel, () -> -4000.0));
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at x RPMs/Run -6000 RPM",
  //         new FlywheelToVelocity(flywheel, () -> -6000.0));
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at x RPMs/Run 0 RPM",
  //         new FlywheelToVelocity(flywheel, () -> 0.0));
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at x RPMs/Run 1000 RPM",
  //         new FlywheelToVelocity(flywheel, () -> 1000.0));
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at x RPMs/Run 2000 RPM",
  //         new FlywheelToVelocity(flywheel, () -> 2000.0));
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at x RPMs/Run 4000 RPM",
  //         new FlywheelToVelocity(flywheel, () -> 4000.0));
  //     SmartDashboard.putData(
  //         flywheelSubsystem.getName() + "/Commands/Run at x RPMs/Run 6000 RPM",
  //         new FlywheelToVelocity(flywheel, () -> 6000.0));
  //   }

}
