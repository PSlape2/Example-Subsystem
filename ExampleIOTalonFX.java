package frc.robot.subsystems.example.exone;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants;
import frc.robot.util.CtreUtil;

public class ExampleIOTalonFX implements ExampleIO {
  protected final TalonFX m_exMotor =
      new TalonFX(Constants.ExampleConstants.kCANID, Constants.CanBuses.kLowerCANBus);
  protected final MotionMagicVoltage positionRequest =
      new MotionMagicVoltage(0.0).withEnableFOC(true);

  public ExampleIOTalonFX() {
    configureMotors();
  }

  protected void configureMotors() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput =
        new MotorOutputConfigs()
            .withNeutralMode(NeutralModeValue.Brake)
            .withInverted(InvertedValue.CounterClockwise_Positive);
    config.CurrentLimits =
        new CurrentLimitsConfigs()
            .withStatorCurrentLimit(Constants.ExampleConstants.kStatorCurrentLimitAmps)
            .withStatorCurrentLimitEnable(true)
            .withSupplyCurrentLimit(Constants.ExampleConstants.kSupplyCurrentLimitAmps)
            .withSupplyCurrentLimitEnable(true);
    config.Feedback =
        new FeedbackConfigs().withSensorToMechanismRatio(Constants.ExampleConstants.kReduction);
    config.Slot0 =
        new Slot0Configs()
            .withKP(Constants.ExampleConstants.kP)
            .withKV(Constants.ExampleConstants.kV);
    config.MotionMagic =
        new MotionMagicConfigs()
            .withMotionMagicCruiseVelocity(
                metersToMechanismRotations(Constants.ExampleConstants.kVelMetersPerSecond))
            .withMotionMagicAcceleration(
                metersToMechanismRotations(
                    Constants.ExampleConstants.kAccelMetersPerSecondSquared));
    config.SoftwareLimitSwitch =
        new SoftwareLimitSwitchConfigs()
            .withForwardSoftLimitEnable(true)
            .withForwardSoftLimitThreshold(
                metersToMechanismRotations(Constants.ExampleConstants.kMaxHeightMeters))
            .withReverseSoftLimitEnable(true)
            .withReverseSoftLimitThreshold(
                metersToMechanismRotations(Constants.ExampleConstants.kMinHeightMeters));

    CtreUtil.reportIfNotOk("configure example", m_exMotor.getConfigurator().apply(config));
  }

  @Override
  public void updateInputs(ExampleInputs inputs) {
    inputs.heightMeters =
        mechanismRotationsToMeters(m_exMotor.getPosition().refresh().getValueAsDouble());
    inputs.velocityMetersPerSecond =
        mechanismRotationsToMeters(m_exMotor.getVelocity().refresh().getValueAsDouble());
    inputs.appliedVolts = m_exMotor.getMotorVoltage().refresh().getValueAsDouble();
    inputs.statorCurrentAmps = m_exMotor.getStatorCurrent().refresh().getValueAsDouble();
    inputs.supplyCurrentAmps = m_exMotor.getSupplyCurrent().refresh().getValueAsDouble();
  }

  @Override
  public void setHeightMeters(double heightMeters) {
    m_exMotor.setControl(positionRequest.withPosition(metersToMechanismRotations(heightMeters)));
  }

  @Override
  public void stop() {
    m_exMotor.stopMotor();
  }

  protected static double metersToMechanismRotations(double meters) {
    return meters / Constants.ExampleConstants.kDrumCircumferenceMeters;
  }

  protected static double mechanismRotationsToMeters(double rotations) {
    return rotations * Constants.ExampleConstants.kDrumCircumferenceMeters;
  }

  protected static double metersToMotorRotations(double meters) {
    return metersToMechanismRotations(meters) * Constants.ExampleConstants.kReduction;
  }
}
