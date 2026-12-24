package frc.robot.io.implementations.motor;

import frc.robot.subsystems.interfaces.SimpleMotor.SimpleMotorSettings;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.util.Nat;
import org.wpilib.simulation.DCMotorSim;

/**
 * A "Stub" implementation of a MotorIO that can be used for initial software bring-up/testing in
 * simulation.
 */
public class MotorIOStub extends MotorIOBase {
  private final DCMotorSim motorSim;
  private double appliedVolts = 0;
  private SimpleMotorSettings simpleMotorSettings;

  public MotorIOStub(MotorIOBaseSettings motorSettings, SimpleMotorSettings simpleMotorSettings) {
    super(motorSettings);

    this.simpleMotorSettings = simpleMotorSettings;

    // 2026: used LinearSystemId.createDCMotorSystem
    // revmoved in 2027, copied over from 2026
    LinearSystem<N2, N1, N2> DCMotorSystem =
        new LinearSystem<>(
            MatBuilder.fill(
                Nat.N2(),
                Nat.N2(),
                0,
                1,
                0,
                -motorSettings.motor.gearing
                    * motorSettings.motor.gearing
                    * simpleMotorSettings.motor.Kt
                    / (simpleMotorSettings.motor.Kv
                        * simpleMotorSettings.motor.R
                        * simpleMotorSettings.moiKgMetersSquared)),
            VecBuilder.fill(
                0,
                motorSettings.motor.gearing
                    * simpleMotorSettings.motor.Kt
                    / (simpleMotorSettings.motor.R * simpleMotorSettings.moiKgMetersSquared)),
            Matrix.eye(Nat.N2()),
            new Matrix<>(Nat.N2(), Nat.N1()));

    motorSim = new DCMotorSim(DCMotorSystem, simpleMotorSettings.motor);
  }

  @Override
  public void setVoltage(double volts) {
    appliedVolts = calculateSafeVoltage(volts, settings.motor.inverted);
  }

  @Override
  public void updateInputs(MotorIOInputs inputs) {
    motorSim.setInputVoltage(appliedVolts);
    motorSim.update(0.02);

    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = motorSim.getMotorCurrent();
    inputs.velocityRadPerSec = motorSim.getAngularVelocity();
    inputs.positionRad = motorSim.getAngularPosition();
    inputs.accelerationRadPerSecSq = motorSim.getAngularAcceleration();

    // Simulate limit switch behavior
    if (motorSim.getAngularPosition() <= simpleMotorSettings.minPositionInRads) {
      inputs.reverseLimit = true;
    } else {
      inputs.reverseLimit = false;
    }

    if (motorSim.getAngularPosition() >= simpleMotorSettings.maxPositionInRads) {
      inputs.forwardLimit = true;
    } else {
      inputs.forwardLimit = false;
    }

    super.updateInputs(inputs);
  }
}
