// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static first.robot.constants.Constants.DriverConstants.DRIVER_CONTROLLER_PORT;

import dev.doglog.DogLog;
import dev.doglog.DogLogOptions;
import first.robot.mechanisms.ArmMechanism;
import first.robot.mechanisms.ElevatorMechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;

public class Robot extends OpModeRobot {
  final ArmMechanism armMechanism;
  final ElevatorMechanism elevatorMechanism;
  final CommandGamepad driverController;

  public Robot() {
    DogLog.setOptions(new DogLogOptions()
    .withCaptureDs(true)
    .withCaptureConsole(true));

    DogLog.setPdh(new PowerDistribution(CANPort.CAN_S0));

    elevatorMechanism = new ElevatorMechanism();
    armMechanism = new ArmMechanism(elevatorMechanism.getArmPivotRoot());
    driverController = new CommandGamepad(DRIVER_CONTROLLER_PORT);
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    DogLog.log("Scheduler", Scheduler.getDefault());
  }
}
