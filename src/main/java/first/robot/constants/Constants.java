package first.robot.constants;

import org.wpilib.util.Color8Bit;

public final class Constants {

  public static final class DriverConstants {
    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final double STICK_DEADBAND = 0.1;
  }

  public static final class SimulationConstants {
    public static final double MAX_OUTPUT_VOLTS = 12.0;
    public static final double SIMULATION_PERIOD_SECONDS = 0.02;
  }

  public static final class ArmConstants {
    public static final double UP_POSITION_RADIANS = Math.toRadians(90.0);
    public static final double MIDDLE_POSITION_RADIANS = 0.0;
    public static final double DOWN_POSITION_RADIANS = Math.toRadians(-80.0);

    public static final int MOTOR_COUNT = 1;
    public static final double ARM_LENGTH_METERS = 0.65;
    public static final double ARM_MASS_KILOGRAMS = 2.5;
    public static final double GEARING = 50.0;
    public static final double MIN_ANGLE_RADIANS = -Double.MAX_VALUE;
    public static final double MAX_ANGLE_RADIANS = Double.MAX_VALUE;
    public static final boolean SIMULATE_GRAVITY = true;
    public static final double STARTING_ANGLE_RADIANS = 0.0;
    public static final double VOLTAGE_RAMP_RATE_VOLTS_PER_SECOND = 96.0;

    public static final double POSITION_KP = 15.0;
    public static final double POSITION_KI = 0.0;
    public static final double POSITION_KD = 0.3;
    public static final double POSITION_KG = 0.267011;

    public static final double VISUALIZATION_STARTING_ANGLE_DEGREES = 0.0;
    public static final double VISUALIZATION_LINE_WEIGHT = 6.0;
    public static final Color8Bit VISUALIZATION_COLOR = new Color8Bit(255, 255, 0);
  }

  public static final class ElevatorConstants {
    public static final double UP_POSITION_METERS = 1.0;
    public static final double DOWN_POSITION_METERS = 0.5;

    public static final int MOTOR_COUNT = 1;
    public static final double CARRIAGE_MASS_KILOGRAMS = 5.0;
    public static final double GEARING = 10.0;
    public static final double DRUM_RADIUS_METERS = 0.02;
    public static final double MIN_HEIGHT_METERS = 0.0;
    public static final double MAX_HEIGHT_METERS = 1.5;
    public static final boolean SIMULATE_GRAVITY = true;
    public static final double GRAVITY_METERS_PER_SECOND_SQUARED = 9.80665;
    public static final double MAX_VOLTAGE_RAMP_RATE_VOLTS_PER_SECOND = 96.0;

    public static final double KP = 170.0;
    public static final double KI = 0.0;
    public static final double KD = 3.0;
    public static final double KG = 0.164315;

    public static final double MECHANISM_WIDTH_METERS = 2.0;
    public static final double MECHANISM_HEIGHT_METERS = 2.5;
    public static final double ELEVATOR_X_METERS = 1.0;
    public static final double ELEVATOR_BASE_Y_METERS = 0.1;
    public static final double ELEVATOR_BASE_LENGTH_METERS = 0.2;
    public static final double ELEVATOR_ANGLE_DEGREES = 90.0;
    public static final double VISUALIZATION_LINE_WEIGHT = 6.0;
    public static final Color8Bit VISUALIZATION_COLOR = new Color8Bit(0, 180, 255);
  }
}
