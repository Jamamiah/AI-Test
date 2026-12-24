package first.robot.mechanisms;

import static first.robot.constants.Constants.ElevatorConstants.*;
import static first.robot.constants.Constants.SimulationConstants.*;

import dev.doglog.DogLog;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;

/** Coordinates elevator control, sensor logging, and the shared elevator-arm visualization. */
public class ElevatorMechanism implements Mechanism {
  private final DCMotor motorModel = DCMotor.getKrakenX60(MOTOR_COUNT);
  
  private final ElevatorSim elevatorSim =
      new ElevatorSim(
          motorModel,
          GEARING,
          CARRIAGE_MASS_KILOGRAMS,
          DRUM_RADIUS_METERS,
          MIN_HEIGHT_METERS,
          MAX_HEIGHT_METERS,
          SIMULATE_GRAVITY,
          MIN_HEIGHT_METERS);
  private final boolean isSimulation = RobotBase.isSimulation();
  private double positionMeters = MIN_HEIGHT_METERS;
  private double velocityMetersPerSecond;
  private double appliedVolts;
  private double currentAmps;

  private final Mechanism2d mechanism2d =
      new Mechanism2d(MECHANISM_WIDTH_METERS, MECHANISM_HEIGHT_METERS);
  private final MechanismRoot2d elevatorBase =
      mechanism2d.getRoot("ElevatorBase", ELEVATOR_X_METERS, ELEVATOR_BASE_Y_METERS);

  private final MechanismLigament2d elevatorLigament =
      new MechanismLigament2d(
          "Elevator",
          ELEVATOR_BASE_LENGTH_METERS,
          ELEVATOR_ANGLE_DEGREES,
          VISUALIZATION_LINE_WEIGHT,
          VISUALIZATION_COLOR);

  private final MechanismRoot2d armPivotRoot;

  /**
   * Creates the elevator mechanism and initializes its shared visualization.
   */
  public ElevatorMechanism() {
    elevatorBase.append(elevatorLigament);
    armPivotRoot =
        mechanism2d.getRoot(
            "ArmPivot",
            ELEVATOR_X_METERS, 
            ELEVATOR_BASE_Y_METERS + ELEVATOR_BASE_LENGTH_METERS);
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  /**
   * Returns the root that keeps the arm pivot attached to the elevator tip.
   *
   * @return the shared visualization root for the arm ligament
   */
  public MechanismRoot2d getArmPivotRoot() {
    return armPivotRoot;
  }

  /** Refreshes and logs elevator inputs, then updates the elevator and attached arm pivot. */
  private void periodic() {
    if (isSimulation) {
      elevatorSim.setInputVoltage(appliedVolts);
      elevatorSim.update(SIMULATION_PERIOD_SECONDS);

      positionMeters = elevatorSim.getPosition();
      velocityMetersPerSecond = elevatorSim.getVelocity();
      currentAmps = Math.abs(elevatorSim.getCurrentDraw());
    }

    double extensionMeters = Math.clamp(positionMeters, MIN_HEIGHT_METERS, MAX_HEIGHT_METERS);
    double elevatorLengthMeters = ELEVATOR_BASE_LENGTH_METERS + extensionMeters;

    elevatorLigament.setLength(elevatorLengthMeters);
    armPivotRoot.setPosition(ELEVATOR_X_METERS, ELEVATOR_BASE_Y_METERS + elevatorLengthMeters);

    DogLog.log("Elevator/PositionMeters", positionMeters, "m");
    DogLog.log("Elevator/VelocityMetersPerSecond", velocityMetersPerSecond, "m/s");
    DogLog.log("Elevator/AppliedVolts", appliedVolts, "V");
    DogLog.log("Elevator/CurrentAmps", currentAmps, "A");
    DogLog.log("Elevator/Mechanism2d", mechanism2d);
  }

  /**
   * Creates a command that controls elevator velocity from a joystick input.
   *
   * <p>The input is inverted, values inside the deadband request zero velocity, and the PID
   * controller adjusts motor voltage to track the requested velocity, with gravity feedforward
   * supporting the carriage load. Motor output is set to zero when the command ends.
   *
   * @param stickSupplier joystick value, typically in the range [-1, 1]
   * @return a continuously running manual-control command
   */
  public Command manualCommand(DoubleSupplier stickSupplier) {
    return run(coroutine -> {

          SlewRateLimiter voltageLimiter = new SlewRateLimiter(MAX_VOLTAGE_RAMP_RATE_VOLTS_PER_SECOND);

          try {
            while (true) {
              double stick = -stickSupplier.getAsDouble();
              
              double requestedVoltage = stick * MAX_OUTPUT_VOLTS;

              double volts = requestedVoltage + KG;
              volts = Math.clamp(volts, -MAX_OUTPUT_VOLTS, MAX_OUTPUT_VOLTS);
              volts = voltageLimiter.calculate(volts);

              DogLog.log("Elevator/ManualControl/GravityFeedforwardVolts", KG, "V");
              DogLog.log("Elevator/ManualControl/RequestedVoltage", requestedVoltage, "V");
              DogLog.log("Elevator/ManualControl/MeasuredMetersPerSecond", velocityMetersPerSecond, "m/s");

              setVoltage(volts);
              coroutine.yield();
            }
          } finally {
            setVoltage(0.0);
          }

        })
        .named("Elevator Manual Control");
  }

  /**
   * Creates a command that moves the elevator to a target height using the tunable PID gains.
   *
   * <p>Output voltage is limited to the supported range and ramp-limited. Motor output is set to
   * zero when the command ends.
   *
   * @param targetPositionMeters desired elevator height in meters
   * @return a continuously running position-control command
   */
  public Command positionCommand(double targetPositionMeters) {
    return run(coroutine -> {

          PIDController controller = new PIDController(KP, KI, KD);
          SlewRateLimiter voltageLimiter = new SlewRateLimiter(MAX_VOLTAGE_RAMP_RATE_VOLTS_PER_SECOND);
            
          try {
            while (true) {
              controller.setPID(KP, KI, KD);

              double clampedTarget = Math.clamp(targetPositionMeters, MIN_HEIGHT_METERS, MAX_HEIGHT_METERS);
              double volts = controller.calculate(positionMeters, clampedTarget);
              volts = Math.clamp(volts, -MAX_OUTPUT_VOLTS, MAX_OUTPUT_VOLTS) + KG;
              volts = voltageLimiter.calculate(volts);

              setVoltage(volts);
              coroutine.yield();
            }
          } finally {
            setVoltage(0.0);
          }

        })
        .named("Elevator Position Control");
  }

  private void setVoltage(double volts) {
    appliedVolts = isSimulation ? Math.clamp(volts, -MAX_OUTPUT_VOLTS, MAX_OUTPUT_VOLTS) : 0.0;
  }
}
