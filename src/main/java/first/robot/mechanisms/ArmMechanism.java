package first.robot.mechanisms;

import static first.robot.constants.Constants.ArmConstants.*;
import static first.robot.constants.Constants.DriverConstants.STICK_DEADBAND;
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
import org.wpilib.math.util.MathUtil;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.simulation.SingleJointedArmSim;

/** Coordinates arm control and sensor logging for the arm attached to the elevator. */
public class ArmMechanism implements Mechanism {
  private final DCMotor motorModel = DCMotor.getKrakenX60(MOTOR_COUNT);
  private final SingleJointedArmSim armSim =
      new SingleJointedArmSim(
          motorModel,
          GEARING,
          SingleJointedArmSim.estimateMOI(ARM_LENGTH_METERS, ARM_MASS_KILOGRAMS),
          ARM_LENGTH_METERS,
          MIN_ANGLE_RADIANS,
          MAX_ANGLE_RADIANS,
          SIMULATE_GRAVITY,
          STARTING_ANGLE_RADIANS);
  private final boolean isSimulation = RobotBase.isSimulation();
  private double positionRadians = STARTING_ANGLE_RADIANS;
  private double velocityRadiansPerSecond;
  private double appliedVolts;
  private double currentAmps;

  private final MechanismLigament2d armLigament =
      new MechanismLigament2d(
          "Arm",
          ARM_LENGTH_METERS,
          VISUALIZATION_STARTING_ANGLE_DEGREES,
          VISUALIZATION_LINE_WEIGHT,
          VISUALIZATION_COLOR);

  /**
   * Creates the arm mechanism and attaches its visualization at the provided elevator tip.
   *
   * @param armPivotRoot shared visualization root positioned at the elevator tip
   */
  public ArmMechanism(MechanismRoot2d armPivotRoot) {
    armPivotRoot.append(armLigament);
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  private void periodic() {
    if (isSimulation) {
      armSim.setInputVoltage(appliedVolts);
      armSim.update(SIMULATION_PERIOD_SECONDS);

      positionRadians = armSim.getAngle();
      velocityRadiansPerSecond = armSim.getVelocity();
      currentAmps = Math.abs(armSim.getCurrentDraw());
    }

    armLigament.setAngle(Math.toDegrees(positionRadians));
    DogLog.log("Arm/PositionRadians", positionRadians, "rad");
    DogLog.log("Arm/VelocityRadiansPerSecond", velocityRadiansPerSecond, "rad/s");
    DogLog.log("Arm/AppliedVolts", appliedVolts, "V");
    DogLog.log("Arm/CurrentAmps", currentAmps, "A");
  }

  /**
   * Creates a command that controls the arm voltage from a joystick input.
   *
   * <p>The input is inverted, values inside the deadband are ignored, and voltage changes are
   * ramp-limited. Motor output is set to zero when the command ends.
   *
   * @param stickSupplier joystick value, typically in the range [-1, 1]
   * @return a continuously running manual-control command
   */
  public Command manualCommand(DoubleSupplier stickSupplier) {
    return run(coroutine -> {

          SlewRateLimiter voltageLimiter = new SlewRateLimiter(VOLTAGE_RAMP_RATE_VOLTS_PER_SECOND);

          try {
            while (true) {
              double stick = -stickSupplier.getAsDouble();

              double gravityFeedforwardVolts = POSITION_KG * Math.cos(positionRadians);
              double volts =
                  MathUtil.applyDeadband(stick, STICK_DEADBAND) * MAX_OUTPUT_VOLTS
                      + gravityFeedforwardVolts;
              volts = Math.clamp(volts, -MAX_OUTPUT_VOLTS, MAX_OUTPUT_VOLTS);
              volts = voltageLimiter.calculate(volts);

              DogLog.log("Arm/GravityFeedforwardVolts", gravityFeedforwardVolts, "V");
              setVoltage(volts);
              coroutine.yield();
            }
          } finally {
            setVoltage(0.0);
          }

        })
        .named("Arm Manual Control");
  }

  /**
   * Creates a command that moves the arm to a target angle using the tunable PID gains.
   *
   * <p>Output voltage is limited to the supported range and ramp-limited. Motor output is set to
   * zero when the command ends.
   *
   * @param targetPositionRadians desired arm angle in radians
   * @return a continuously running position-control command
   */
  public Command positionCommand(double targetPositionRadians) {
    return run(coroutine -> {

          PIDController controller = new PIDController(POSITION_KP, POSITION_KI, POSITION_KD);
          SlewRateLimiter voltageLimiter = new SlewRateLimiter(VOLTAGE_RAMP_RATE_VOLTS_PER_SECOND);

          controller.setPID(POSITION_KP, POSITION_KI, POSITION_KD);

          try {
            while (true) {
              double pidVolts = controller.calculate(positionRadians, targetPositionRadians);
              double gravityFeedforwardVolts = POSITION_KG * Math.cos(positionRadians);
              double volts = pidVolts + gravityFeedforwardVolts;
              volts = Math.clamp(volts, -MAX_OUTPUT_VOLTS, MAX_OUTPUT_VOLTS);
              volts = voltageLimiter.calculate(volts);

              DogLog.log("Arm/GravityFeedforwardVolts", gravityFeedforwardVolts, "V");
              setVoltage(volts);
              coroutine.yield();
            }
          } finally {
            setVoltage(0.0);
          }
          
        })
        .named("Arm Position Control");
  }

  private void setVoltage(double volts) {
    appliedVolts = isSimulation ? Math.clamp(volts, -MAX_OUTPUT_VOLTS, MAX_OUTPUT_VOLTS) : 0.0;
  }

}
