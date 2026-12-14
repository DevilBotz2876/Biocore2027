package frc.robot.io.implementations.motor;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.Units;
import java.util.Properties;

public class MotorIOTalonFx extends MotorIOBase {
  public static class TalonFxSettings {
    public int canPortId = 0;
    public int canDeviceId = 0;
    public double supplyCurrentLimitAmps;
    public double supplyCurrentLowerLimitAmps;
    public double supplyCurrentLowerTimeSeconds;

    public double statorCurrentLimitAmps;
    public boolean enableStatorCurrentLimit;

    public double peakForwardVoltage;
    public double peakReverseVoltage;

    /**
     * Created and returns the TalonFxSettings from the properties using the subsystem name as a
     * prefix.
     *
     * @param properties the properties that include the talon setting
     * @param subsystemName the name of the subsystem that is used in the properties
     * @return a TalonFxSettings with values matching the properties
     */
    public static TalonFxSettings getSettings(Properties properties, String subsystemName) {
      TalonFxSettings talonSettings = new TalonFxSettings();
      talonSettings.canDeviceId =
          Integer.parseInt(properties.getProperty(subsystemName + ".talonFXSettings.canDeviceId"));
      talonSettings.canPortId =
          Integer.parseInt(properties.getProperty(subsystemName + ".talonFXSettings.canPortId"));
      talonSettings.supplyCurrentLimitAmps =
          Double.parseDouble(
              properties.getProperty(subsystemName + ".talonFXSettings.supplyCurrentLimitAmps"));
      talonSettings.supplyCurrentLowerLimitAmps =
          Double.parseDouble(
              properties.getProperty(
                  subsystemName + ".talonFXSettings.supplyCurrentLowerLimitAmps"));
      talonSettings.supplyCurrentLowerTimeSeconds =
          Double.parseDouble(
              properties.getProperty(
                  subsystemName + ".talonFXSettings.supplyCurrentLowerTimeSeconds"));

      talonSettings.statorCurrentLimitAmps =
          Double.parseDouble(
              properties.getProperty(subsystemName + ".talonFXSettings.statorCurrentLimitAmps"));
      talonSettings.enableStatorCurrentLimit =
          Boolean.parseBoolean(
              properties.getProperty(subsystemName + ".talonFXSettings.enableStatorCurrentLimit"));
      talonSettings.peakForwardVoltage =
          Math.clamp(
              Double.parseDouble(
                  properties.getProperty(subsystemName + ".talonFXSettings.peakForwardVoltage")),
              0.0,
              12.0);
      talonSettings.peakReverseVoltage =
          Math.clamp(
              Double.parseDouble(
                  properties.getProperty(subsystemName + ".talonFXSettings.peakReverseVoltage")),
              -12.0,
              0);

      return talonSettings;
    }
  }

  MotorIOBaseSettings motorSettings;

  private final TalonFX motorFx;

  public MotorIOTalonFx(MotorIOBaseSettings motorSettings, TalonFxSettings talonFxSettings) {
    super(motorSettings);
    this.motorSettings = motorSettings;

    CANPort port;
    switch (talonFxSettings.canPortId) {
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

    motorFx = new TalonFX(talonFxSettings.canDeviceId, new CANBus(port));

    TalonFXConfiguration toConfigure = new TalonFXConfiguration();
    CurrentLimitsConfigs currentLimitsConfigs = new CurrentLimitsConfigs();

    currentLimitsConfigs
        .withSupplyCurrentLowerLimit(Units.Amps.of(talonFxSettings.supplyCurrentLowerLimitAmps))
        .withSupplyCurrentLimit(Units.Amps.of(talonFxSettings.supplyCurrentLimitAmps))
        .withSupplyCurrentLowerTime(Units.Seconds.of(talonFxSettings.supplyCurrentLowerTimeSeconds))
        .withSupplyCurrentLimitEnable(true);

    currentLimitsConfigs
        .withStatorCurrentLimit(Units.Amps.of(talonFxSettings.statorCurrentLimitAmps))
        .withStatorCurrentLimitEnable(talonFxSettings.enableStatorCurrentLimit);

    // Peak output of 12 V
    toConfigure
        .Voltage
        .withPeakForwardVoltage(Units.Volts.of(talonFxSettings.peakForwardVoltage))
        .withPeakReverseVoltage(Units.Volts.of(talonFxSettings.peakReverseVoltage));

    toConfigure.CurrentLimits = currentLimitsConfigs;

    toConfigure.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    if (motorSettings.motor.inverted) {
      toConfigure.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    }
    toConfigure.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    motorFx.getConfigurator().apply(toConfigure);
  }

  @Override
  public void setVoltage(double volts) {
    // Inversion is handled in the Talon FX Controller config, always set it to false
    motorFx.setVoltage(calculateSafeVoltage(volts, false));
  }

  @Override
  public void updateInputs(MotorIOInputs inputs) {
    inputs.appliedVolts = motorFx.getMotorVoltage().getValueAsDouble();
    inputs.currentAmps = motorFx.getSupplyCurrent().getValueAsDouble();
    // inputs.currentStatorAmps = motorFx.getStatorCurrent().getValueAsDouble();

    inputs.positionRad =
        org.wpilib.math.util.Units.rotationsToRadians(
            motorFx.getPosition().getValueAsDouble() / motorSettings.motor.gearing);
    inputs.velocityRadPerSec =
        org.wpilib.math.util.Units.rotationsToRadians(
            motorFx.getVelocity().getValueAsDouble() / motorSettings.motor.gearing);

    inputs.isConnected = motorFx.isConnected();
    inputs.statorCurrentAmps = motorFx.getStatorCurrent().getValueAsDouble();
    inputs.torqueCurrentAmps = motorFx.getTorqueCurrent().getValueAsDouble();
    inputs.motorStallCurrentAmps = motorFx.getMotorStallCurrent().getValueAsDouble();
    super.updateInputs(inputs);
  }

  @Override
  public void resetEncoder(double positionRad) {
    motorFx.setPosition(
        org.wpilib.math.util.Units.radiansToRotations(
            positionRad * motorSettings.motor.gearing));
  }
}
