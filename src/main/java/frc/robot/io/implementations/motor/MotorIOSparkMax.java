package frc.robot.io.implementations.motor;

// import com.revrobotics.PersistMode;
// import com.revrobotics.RelativeEncoder;
// import com.revrobotics.ResetMode;
// import com.revrobotics.spark.SparkClosedLoopController;
// import com.revrobotics.spark.SparkLowLevel.MotorType;
// import com.revrobotics.spark.SparkMax;
// import com.revrobotics.spark.config.SparkBaseConfig;
// import com.revrobotics.spark.config.SparkMaxConfig;
import java.util.Properties;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.DigitalInput;

/** A "SparkMax" controller implementation of a MotorIO */
public class MotorIOSparkMax extends MotorIOBase {
  public static class SparkMaxSettings {
    public int canPortId = 0;
    public int canDeviceId = 0;
    public int stallCurrentLimitAmps = 60; // the current Limit at 0 RPM
    public int freeCurrentLimitAmps = 40; // the current Limit at free speed (5700RPM for NEO).
    public int secondaryCurrentLimitAmps = 0; //

    /**
     * Created and returns the SparkMaxSettings from the properties using the subsystem name as a
     * prefix.
     *
     * @param properties the properties that include the talon setting
     * @param subsystemName the name of the subsystem that is used in the properties
     * @return a SparkMaxSettings with values matching the properties
     */
    public static SparkMaxSettings getSettings(Properties properties, String subsystemName) {
      SparkMaxSettings sparkMaxSettings = new SparkMaxSettings();

      sparkMaxSettings.stallCurrentLimitAmps =
          Integer.parseInt(
              properties.getProperty(subsystemName + ".sparkMaxSettings.stallCurrentLimitAmps"));

      sparkMaxSettings.freeCurrentLimitAmps =
          Integer.parseInt(
              properties.getProperty(subsystemName + ".sparkMaxSettings.freeCurrentLimitAmps"));

      sparkMaxSettings.secondaryCurrentLimitAmps =
          Integer.parseInt(
              properties.getProperty(
                  subsystemName + ".sparkMaxSettings.secondaryCurrentLimitAmps"));

      return sparkMaxSettings;
    }
  }

  MotorIOBaseSettings motorSettings;

  // SparkMax Controller
  // private final SparkMax motor;
  // private final RelativeEncoder encoder;
  // private final SparkClosedLoopController pid;
  // SparkMaxConfig motorConfig = new SparkMaxConfig();

  DigitalInput reverseLimit = null;
  DigitalInput forwardLimit = null;

  public MotorIOSparkMax(MotorIOBaseSettings motorSettings, SparkMaxSettings sparkMaxSettings) {
    super(motorSettings);
    this.motorSettings = motorSettings;

    CANPort port;
    switch (sparkMaxSettings.canPortId) {
      case 0:
        port = CANPort.CAN_S0;
        break;
      case 1:
        port = CANPort.CAN_S1;
        break;
      case 2:
        port = CANPort.CAN_S2;
        break;
      case 3:
        port = CANPort.CAN_S3;
        break;
      case 4:
        port = CANPort.CAN_S4;
        break;
      default:
        throw new Error("CAN PORT ID does not fall in range 0-4");
    }

    // motor = new SparkMax(port, sparkMaxSettings.canDeviceId, MotorType.kBrushless);
    // // Set motor to brake mode so shooter stops spinning immediately

    // motorConfig
    //     .inverted(motorSettings.motor.inverted)
    //     .smartCurrentLimit(
    //         sparkMaxSettings.stallCurrentLimitAmps, sparkMaxSettings.freeCurrentLimitAmps)
    //     .secondaryCurrentLimit(sparkMaxSettings.secondaryCurrentLimitAmps)
    //     .idleMode(SparkBaseConfig.IdleMode.kBrake);

    // motorConfig.closedLoop.pid(
    //     motorSettings.pid.getP(), motorSettings.pid.getI(), motorSettings.pid.getD());

    // // Last thing we do is save all settings to flash on sparkmax
    // motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    // encoder = motor.getEncoder();
    // pid = motor.getClosedLoopController();

    // if (motorSettings.reverseLimitChannel > -1) {
    //   reverseLimit = new DigitalInput(motorSettings.reverseLimitChannel);
    // }
    // if (motorSettings.forwardLimitChannel > -1) {
    //   forwardLimit = new DigitalInput(motorSettings.forwardLimitChannel);
    // }
  }

  @Override
  public void updateInputs(MotorIOInputs inputs) {
    // inputs.appliedVolts = motor.getAppliedOutput().get() * motor.getBusVoltage().get();
    // inputs.currentAmps = motor.getOutputCurrent().get();
    // inputs.velocityRadPerSec =
    //     UnitConversions.rotationsPerMinuteToRadiansPerSecond(
    //         encoder.getVelocity().get() / motorSettings.motor.gearing);
    // inputs.positionRad =
    //     UnitConversions.rotationsToRadians(encoder.getPosition().get() /
    // motorSettings.motor.gearing);
    // inputs.forwardLimit = getForwardLimit();
    // inputs.reverseLimit = getReverseLimit();

    // super.updateInputs(inputs);
  }

  @Override
  public void setVoltage(double volts) {
    // Inversion is handled in the SparkMax Controller config, always set it to false
    // motor.setVoltage(calculateSafeVoltage(volts, false));
  }

  /*
  @Override
  public boolean setVelocity(double velocityRadPerSec, double ffVolts) {
    REVLibError result;

    result =
        pid.setReference(
            UnitConversions.radiansPerSecondToRotationsPerMinute(velocityRadPerSec),
            ControlType.kMAXMotionVelocityControl,
            ClosedLoopSlot.kSlot0,
            ffVolts);
    return result == REVLibError.kOk;
  }

  @Override
  public boolean setPosition(double positionRad, double ffVolts) {
    REVLibError result;
    result =
        pid.setReference(
            UnitConversions.radiansToRotations(positionRad),
            ControlType.kMAXMotionPositionControl,
            ClosedLoopSlot.kSlot0,
            ffVolts);
    return result == REVLibError.kOk;
  }
    */

  @Override
  public void resetEncoder(double positionRad) {
    // encoder.setPosition(UnitConversions.radiansToRotations(positionRad) *
    // settings.motor.gearing);
  }

  private boolean getForwardLimit() {
    if (forwardLimit == null) {
      return false;
    }
    // TODO: check if fwd limit switch is configured/plugged directly into spark max
    // motor.getForwardLimitSwitch()
    boolean limit = forwardLimit.get();
    if (motorSettings.forwardLimitNegate) {
      return !limit;
    }
    return limit;
  }

  private boolean getReverseLimit() {
    if (reverseLimit == null) {
      return false;
    }
    // TODO: check if reverse limit switch is configured/plugged directly into spark max
    // motor.getReverseLimitSwitch()
    boolean limit = reverseLimit.get();
    if (motorSettings.reverseLimitNegate) {
      return !limit;
    }
    return limit;
  }
}
