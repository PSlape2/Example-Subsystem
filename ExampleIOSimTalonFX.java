package frc.robot.subsystems.example.exone;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import frc.robot.Constants.ExampleConstants;

public class ExampleIOSimTalonFX extends ExampleIOTalonFX {
  private final ElevatorSim m_elevatorSim =
      new ElevatorSim(
          DCMotor.getKrakenX60(1),
          ExampleConstants.kReduction,
          ExampleConstants.kCarriageMassKg,
          ExampleConstants.kDrumRadiusMeters,
          ExampleConstants.kMinHeightMeters,
          ExampleConstants.kMaxHeightMeters,
          true,
          ExampleConstants.kMinHeightMeters);

  public ExampleIOSimTalonFX() {
    super();
    configureSim();
  }

  private void configureSim() {
    var simState = m_exMotor.getSimState();
    simState.Orientation = ChassisReference.CounterClockwise_Positive;
    simState.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(ExampleInputs inputs) {
    var simState = m_exMotor.getSimState();

    simState.setSupplyVoltage(RobotController.getBatteryVoltage());

    double appliedVolts = simState.getMotorVoltageMeasure().baseUnitMagnitude();

    m_elevatorSim.setInputVoltage(appliedVolts);
    m_elevatorSim.update(0.02);

    double elevatorPos = m_elevatorSim.getPositionMeters();
    double elevatorVel = m_elevatorSim.getVelocityMetersPerSecond();
    
    simState.setRawRotorPosition(metersToMotorRotations(elevatorPos));
    simState.setRotorVelocity(metersToMotorRotations(elevatorVel));

    m_elevatorSim.update(0.02);

    inputs.heightMeters = elevatorPos;
    inputs.velocityMetersPerSecond = elevatorVel;
    inputs.appliedVolts = appliedVolts;
    inputs.statorCurrentAmps = Math.abs(m_elevatorSim.getCurrentDrawAmps());
    inputs.supplyCurrentAmps = inputs.statorCurrentAmps;
  }
}
