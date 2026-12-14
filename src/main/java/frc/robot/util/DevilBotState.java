package frc.robot.util;

import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import java.util.Optional;

public class DevilBotState {
  public static boolean isRedAlliance() {
    Optional<Alliance> alliance = MatchState.getAlliance();

    if (alliance.isPresent()) {
      return (Alliance.RED == alliance.get());
    }

    return false; // Default to blue alliance if driver station doesn't indicate alliance
  }

  public enum State {
    UNKNOWN,
    DISABLED,
    AUTO,
    TELEOP,
    TEST
  }

  private static State state = State.UNKNOWN;
  private static boolean stateChanged;

  public static void setState(State state) {
    if (state != DevilBotState.state) {
      stateChanged = true;
    }
    DevilBotState.state = state;
  }

  public static State getState() {
    return DevilBotState.state;
  }

  public static boolean stateChanged() {
    if (stateChanged) {
      stateChanged = false;
      return true;
    }
    return false;
  }
}
