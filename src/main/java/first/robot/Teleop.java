// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static first.robot.constants.Constants.ArmConstants.*;
import static first.robot.constants.Constants.ElevatorConstants.*;

import org.wpilib.opmode.OpMode;
import org.wpilib.command3.Command;

@org.wpilib.opmode.Teleop
public class Teleop implements OpMode {
  public Teleop(Robot robot) {
    Command manualArmCommand = robot.armMechanism.manualCommand(robot.driverController::getLeftY);
    Command manualElevatorCommand = robot.elevatorMechanism.manualCommand(robot.driverController::getRightY);

    robot.driverController.faceUp().onTrue(
        robot.armMechanism.positionCommand(UP_POSITION_RADIANS));
    robot.driverController.faceRight().onTrue(
        robot.armMechanism.positionCommand(MIDDLE_POSITION_RADIANS));
    robot.driverController.faceDown().onTrue(
        robot.armMechanism.positionCommand(DOWN_POSITION_RADIANS));
    robot.driverController.back().onTrue(manualArmCommand);

    robot.driverController.dpadUp().onTrue(
        robot.elevatorMechanism.positionCommand(UP_POSITION_METERS));
    robot.driverController.dpadDown().onTrue(
        robot.elevatorMechanism.positionCommand(DOWN_POSITION_METERS));
    robot.driverController.back().onTrue(manualElevatorCommand);
    
    robot.armMechanism.setDefaultCommand(manualArmCommand);
    robot.elevatorMechanism.setDefaultCommand(manualElevatorCommand);
  }
}
