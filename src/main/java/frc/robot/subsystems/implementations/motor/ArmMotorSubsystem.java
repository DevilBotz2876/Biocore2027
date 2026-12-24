package frc.robot.subsystems.implementations.motor;

import frc.robot.io.interfaces.MotorIO;
import frc.robot.subsystems.interfaces.Arm;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;
import org.wpilib.math.trajectory.TrapezoidProfile.State;
import org.wpilib.math.trajectory.TrapezoidProfileSample;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.telemetry.Telemetry;

public class ArmMotorSubsystem extends MotorSubsystem implements Arm {
  private final ArmSettings settings;
  private double targetAngleDegrees = 0;
  private double targetAngleRad = 0;

  /* 2D Simulation */
  private final Mechanism2d mech2d;
  private final MechanismLigament2d armSegment;

  private TrapezoidProfile.Constraints motionProfileConstraintsDegrees = new Constraints(0.1, 0.1);

  public ArmMotorSubsystem(MotorIO io, String name, ArmSettings settings) {
    super(io, "Arm[" + name + "]");
    this.settings = settings;

    resetEncoder(UnitConversions.degreesToRadians(settings.startingAngleInDegrees));
    setMotionProfileConstraintsDegrees(
        new Constraints(
            settings.maxVelocityInDegreesPerSecond,
            settings.maxAccelerationInDegreesPerSecondSquared));

    double sim2dSize = settings.armLengthInMeters * 64 * 2;
    mech2d = new Mechanism2d(sim2dSize, sim2dSize);

    MechanismRoot2d armPivot2d = mech2d.getRoot(getName() + "Pivot", sim2dSize / 2, sim2dSize / 2);

    armSegment =
        armPivot2d.append(
            new MechanismLigament2d(
                getName(), sim2dSize / 2, settings.startingAngleInDegrees, 15, settings.color));
  }

  @Override
  public void periodic() {
    super.periodic();
    if (motionProfileEnabled && motionProfileConstraintsRad != null) {
      TrapezoidProfileSample sample =
          TrapezoidProfile.generate(motionProfileConstraintsRad, nextState, targetState)
              .sampleAt(0.02);
      nextState = new TrapezoidProfile.State(sample.position, sample.velocity);

      io.setPosition(
          nextState.position,
          settings.feedforward.calculate(nextState.position, nextState.velocity));

      Logger.recordOutput(getName() + "/targetMotionProfiledAngleRad", nextState.position);
      Logger.recordOutput(
          getName() + "/targetMotionProfiledAngleDegrees",
          UnitConversions.radiansToDegrees(nextState.position));

      Logger.recordOutput(getName() + "/targetMotionProfiledVelocityRadPerSec", nextState.velocity);
      Logger.recordOutput(
          getName() + "/targetMotionProfiledVelocityDegreesPerSec",
          UnitConversions.radiansToDegrees(nextState.velocity));
    }

    Logger.recordOutput(getName() + "/targetAngleRad", targetAngleRad);
    Logger.recordOutput(getName() + "/targetAngleDegrees", targetAngleDegrees);

    // We get the current angle of the motor and update the 2D sim accordingly
    armSegment.setAngle(UnitConversions.radiansToDegrees(inputs.positionRad));
    Telemetry.log(getName() + "/2D Simulation", mech2d);
  }

  @Override
  public ArmSettings getSettings() {
    return settings;
  }

  @Override
  public double getCurrentAngle() {
    return UnitConversions.radiansToDegrees(inputs.positionRad);
  }

  @Override
  public void setTargetAngle(double degrees) {
    this.targetAngleDegrees = degrees;
    this.targetAngleRad = UnitConversions.degreesToRadians(targetAngleDegrees);

    targetState = new State(this.targetAngleRad, 0);
    if (!motionProfileEnabled) {
      nextState = new TrapezoidProfile.State(inputs.positionRad, inputs.velocityRadPerSec);
    }
    motionProfileEnabled = true;
  }

  @Override
  public double getTargetAngle() {
    return this.targetAngleDegrees;
  }

  @Override
  public boolean isAtMaxLimit() {
    return (getTargetAngle() >= settings.maxAngleInDegrees);
  }

  @Override
  public boolean isAtMinLimit() {
    return (getTargetAngle() <= settings.minAngleInDegrees);
  }

  @Override
  public boolean isAtSetpoint() {
    return (Math.abs(getCurrentAngle() - this.targetAngleDegrees)
        <= settings.targetAngleToleranceInDegrees);
  }

  // @Override
  // public void initSendable(SendableBuilder builder) {
  //   super.initSendable(builder);
  //   builder.addDoubleProperty(
  //       "motionProfile/maxVelocity (deg per sec)", this::getMaxVelocity, this::setMaxVelocity);
  //   builder.addDoubleProperty(
  //       "motionProfile/maxAcceleration (deg per sec^2)",
  //       this::getMaxAcceleration,
  //       this::setMaxAcceleration);
  //   builder.addDoubleProperty(
  //       "feedforward/Ks", () -> null == settings ? 0 : settings.feedforward.getKs(),
  // this::setFFKs);
  //   builder.addDoubleProperty(
  //       "feedforward/Kg", () -> null == settings ? 0 : settings.feedforward.getKg(),
  // this::setFFKg);
  //   builder.addDoubleProperty(
  //       "feedforward/Kv", () -> null == settings ? 0 : settings.feedforward.getKv(),
  // this::setFFKv);
  //   builder.addDoubleProperty(
  //       "feedforward/Ka", () -> null == settings ? 0 : settings.feedforward.getKa(),
  // this::setFFKa);
  // }

  private double getMaxVelocity() {
    if (null != motionProfileConstraintsDegrees) {
      return motionProfileConstraintsDegrees.maxVelocity;
    } else {
      return 0;
    }
  }

  private void setMaxVelocity(double velocityDegreesPerSec) {
    if (motionProfileConstraintsDegrees.maxVelocity != velocityDegreesPerSec)
      setMotionProfileConstraintsDegrees(
          new Constraints(velocityDegreesPerSec, motionProfileConstraintsDegrees.maxAcceleration));
  }

  private double getMaxAcceleration() {
    if (null != motionProfileConstraintsDegrees) {
      return motionProfileConstraintsDegrees.maxAcceleration;
    } else {
      return 0;
    }
  }

  private void setMaxAcceleration(double accelerationDegreesPerSecSquared) {
    if (motionProfileConstraintsDegrees.maxAcceleration != accelerationDegreesPerSecSquared)
      setMotionProfileConstraintsDegrees(
          new Constraints(
              motionProfileConstraintsDegrees.maxVelocity, accelerationDegreesPerSecSquared));
  }

  private void setMotionProfileConstraintsDegrees(Constraints motionProfileConstraintsDegrees) {
    this.motionProfileConstraintsDegrees = motionProfileConstraintsDegrees;
    setMotionProfileConstraintsRad(
        new Constraints(
            UnitConversions.degreesToRadians(motionProfileConstraintsDegrees.maxVelocity),
            UnitConversions.degreesToRadians(motionProfileConstraintsDegrees.maxAcceleration)));
  }

  private void setFFKs(double Ks) {
    settings.feedforward.setKs(Ks);
  }

  private void setFFKg(double Kg) {
    settings.feedforward.setKg(Kg);
  }

  private void setFFKv(double Kv) {
    settings.feedforward.setKv(Kv);
  }

  private void setFFKa(double Ka) {
    settings.feedforward.setKa(Ka);
  }
}
