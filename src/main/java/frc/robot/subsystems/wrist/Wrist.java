// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.wrist;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.wrist.WristConstants.wristExtendedPosition;
import static frc.robot.subsystems.wrist.WristConstants.wristMiddlePosition;
import static frc.robot.subsystems.wrist.WristConstants.wristStartingPosition;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import org.littletonrobotics.junction.Logger;

/** Add your docs here. */
public class Wrist extends SubsystemBase {
  private final WristIO io;
  private final WristIOInputsAutoLogged inputs;

  private final SysIdRoutine wristSysId;

  private final Alert wristDisconnectedAlert;

  public Wrist(WristIO io) {
    this.io = io;
    inputs = new WristIOInputsAutoLogged();

    wristSysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(1.0).per(Second),
                Volts.of(1.0),
                Seconds.of(30),
                (state) -> Logger.recordOutput("Wrist/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (volts) -> io.setVoltage(volts.in(Volts)),
                (log) -> {
                  Logger.recordOutput("Wrist/SysIdVoltage", inputs.wristAppliedVoltage);
                  Logger.recordOutput("Wrist/SysIdVelocity", inputs.wristVelocity);
                  Logger.recordOutput("Wrist/SysIdPosition", inputs.wristPosition);
                },
                this));

    wristDisconnectedAlert = new Alert("Wrist motor is disconnected.", AlertType.kError);
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Wrist", inputs);

    wristDisconnectedAlert.set(!inputs.wristConnected);
  }

  public double getWristPosition() {
    return inputs.wristPosition;
  }

  public double getWristGoal() {
    return inputs.wristGoal;
  }

  public double getWristVelocity() {
    return inputs.wristVelocity;
  }

  public double getWristAppliedVoltage() {
    return inputs.wristAppliedVoltage;
  }

  public double getWristSupplyCurrentAmps() {
    return inputs.wristSupplyCurrentAmps;
  }

  public Command bringWristIn() {
    return this.runOnce(() -> io.setWristGoal(wristStartingPosition));
  }

  public Command bringWristMiddle() {
    return this.runOnce(() -> io.setWristGoal(wristMiddlePosition));
  }

  public Command bringWristOut() {
    return this.runOnce(() -> io.setWristGoal(wristExtendedPosition));
  }

  public Command moveWristToPosition() {
    return this.run(() -> io.wristToPosition());
  }

  public Command runWristSysId() {
    return Commands.sequence(
        wristSysId
            .quasistatic(Direction.kReverse)
            .until(() -> inputs.wristPosition < wristStartingPosition + 0.1)
            .withTimeout(10.0),
        wristSysId
            .quasistatic(Direction.kForward)
            .until(() -> inputs.wristPosition > wristExtendedPosition - 0.1)
            .withTimeout(10.0),
        wristSysId
            .dynamic(Direction.kReverse)
            .until(() -> inputs.wristPosition < wristStartingPosition + 0.1)
            .withTimeout(10.0),
        wristSysId
            .dynamic(Direction.kForward)
            .until(() -> inputs.wristPosition > wristExtendedPosition - 0.1)
            .withTimeout(10.0));
  }
}
