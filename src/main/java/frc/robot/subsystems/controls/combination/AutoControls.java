package frc.robot.subsystems.controls.combination;

import frc.robot.subsystems.controls.combination.DriverControls.DriverControlsSettings;
import java.util.Properties;

public class AutoControls {
  public static class AutoRoutineSettings {

    public static AutoRoutineSettings getAutoRoutineSettings(Properties properties) {
      AutoRoutineSettings settings = new AutoRoutineSettings();

      return settings;
    }
  }

  public static void registerNamedCommands(
      AutoRoutineSettings autoSettings,
      DriverControlsSettings driverSettings) {
  }
}
