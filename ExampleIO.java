package frc.robot.subsystems.example.exone;

public interface ExampleIO {
  default void updateInputs(ExampleInputs inputs) {}

  default void setHeightMeters(double heightMeters) {}

  default void stop() {}

  class ExampleInputs {
    public double heightMeters;
    public double velocityMetersPerSecond;
    public double appliedVolts;
    public double statorCurrentAmps;
    public double supplyCurrentAmps;
  }
}
