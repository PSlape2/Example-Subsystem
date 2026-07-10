package frc.robot.subsystems.example.exone;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

/**
 * Example elevator-style subsystem that demonstrates the project's IO abstraction pattern.
 *
 * <p>The subsystem owns high-level state and setpoint validation, while the injected {@link
 * ExampleIO} implementation handles hardware or simulation details.
 */
public class ExampleSubsystem extends SubsystemBase {
  /** High-level control state for the example mechanism. */
  public enum State {
    /** Motor output is stopped and no position is commanded. */
    DISABLED,
    /** The mechanism is closed-looping to the requested height. */
    POSITION
  }

  private final ExampleIO io;
  private final ExampleIO.ExampleInputs inputs = new ExampleIO.ExampleInputs();

  private State state = State.DISABLED;
  private double requestedHeightMeters;
  private double lastWarnedRequestedHeightMeters = Double.NaN;

  /** Creates an example subsystem with a no-op IO implementation. */
  public ExampleSubsystem() {
    this(new ExampleIO() {});
  }

  /**
   * Creates an example subsystem using the provided IO implementation.
   *
   * @param io hardware, simulation, or test implementation for the mechanism
   */
  public ExampleSubsystem(ExampleIO io) {
    this.io = io;
  }

  /** Disables the subsystem and stops commanding a position. */
  public void stop() {
    state = State.DISABLED;
  }

  /**
   * Requests a closed-loop height setpoint.
   *
   * <p>The requested height is validated here and clamped during {@link #periodic()} before being
   * sent to the IO layer.
   *
   * @param heightMeters desired mechanism height in meters
   * @throws IllegalArgumentException if {@code heightMeters} is NaN or infinite
   */
  public void setHeightMeters(double heightMeters) {
    if (!Double.isFinite(heightMeters)) {
      throw new IllegalArgumentException("Example height must be finite");
    }

    state = State.POSITION;
    requestedHeightMeters = heightMeters;
  }

  /**
   * Gets the current high-level subsystem state.
   *
   * @return current example subsystem state
   */
  public State getState() {
    return state;
  }

  /**
   * Gets the last requested height setpoint.
   *
   * @return requested height in meters
   */
  public double getRequestedHeightMeters() {
    return requestedHeightMeters;
  }

  /**
   * Gets the latest measured mechanism height from the IO layer.
   *
   * @return measured height in meters
   */
  public double getHeightMeters() {
    return inputs.heightMeters;
  }

  /**
   * Checks whether the mechanism is at the requested position.
   *
   * @return true when position mode is active and measured height is within tolerance
   */
  public boolean isReady() {
    return state == State.POSITION
        && MathUtil.isNear(
            inputs.heightMeters,
            requestedHeightMeters,
            Constants.ExampleConstants.kToleranceMeters);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);

    if (state == State.DISABLED) {
      io.stop();
    } else {
      double clampedHeightMeters = clampHeight(requestedHeightMeters);
      if (clampedHeightMeters != requestedHeightMeters
          && lastWarnedRequestedHeightMeters != requestedHeightMeters) {
        DriverStation.reportWarning(
            "Example requested %.3f m outside [%.3f, %.3f] while %s; clamped to %.3f m"
                .formatted(
                    requestedHeightMeters,
                    Constants.ExampleConstants.kMinHeightMeters,
                    Constants.ExampleConstants.kMaxHeightMeters,
                    state,
                    clampedHeightMeters),
            false);
        lastWarnedRequestedHeightMeters = requestedHeightMeters;
      }

      io.setHeightMeters(clampedHeightMeters);
    }
  }

  private static double clampHeight(double heightMeters) {
    return Math.max(
        Constants.ExampleConstants.kMinHeightMeters,
        Math.min(Constants.ExampleConstants.kMaxHeightMeters, heightMeters));
  }
}
