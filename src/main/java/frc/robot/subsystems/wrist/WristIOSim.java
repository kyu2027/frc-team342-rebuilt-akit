// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.wrist;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static frc.robot.subsystems.wrist.WristConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import org.littletonrobotics.junction.LoggedRobot;

/** Add your docs here. */
public class WristIOSim implements WristIO {
  private final DCMotor wristDCMotor;
  private final SingleJointedArmSim wristMotorSim;

  private final ProfiledPIDController wristPID;
  private final ArmFeedforward wristFF;

  private double goal;
  private double appliedVoltage;

  public WristIOSim() {
    wristDCMotor = new DCMotor(12.0, 3.6, 211, 3.6, RPM.of(6784).in(RadiansPerSecond), 1);

    wristMotorSim =
        new SingleJointedArmSim(
            wristDCMotor,
            wristGearRatio,
            wristMotorMOI,
            Units.inchesToMeters(12.0),
            0.0,
            wristExtendedPosition,
            true,
            wristExtendedPosition);

    goal = 0.0;
    appliedVoltage = 0.0;

    wristPID =
        new ProfiledPIDController(
            wristProfiledPIDValues[0],
            wristProfiledPIDValues[1],
            wristProfiledPIDValues[2],
            wristProfiledPIDConstraints);

    wristFF =
        new ArmFeedforward(
            wristFeedforwardValues[0],
            wristFeedforwardValues[1],
            wristFeedforwardValues[2],
            wristFeedforwardValues[3]);
  }

  @Override
  public void updateInputs(WristIOInputs inputs) {
    if (DriverStation.isDisabled()) {
      stopWrist();
    } else {
      wristToPosition();
    }

    inputs.wristConnected = true;
    wristMotorSim.update(LoggedRobot.defaultPeriodSecs);

    inputs.wristVelocity = wristMotorSim.getVelocityRadPerSec();
    inputs.wristPosition = wristMotorSim.getAngleRads();
    inputs.wristGoal = this.goal;

    inputs.wristAppliedVoltage = appliedVoltage + (Math.random() * 1e-9);
    inputs.wristSupplyCurrentAmps = wristMotorSim.getCurrentDrawAmps();
  }

  @Override
  public void setVoltage(double voltage) {
    wristMotorSim.setInputVoltage(voltage);
    appliedVoltage = voltage;
  }

  @Override
  public void setWristGoal(double goal) {
    this.goal = MathUtil.clamp(goal, wristStartingPosition, wristExtendedPosition);
  }

  @Override
  public void wristToPosition() {
    double pidOutput = wristPID.calculate(wristMotorSim.getAngleRads(), goal);
    double feedforward =
        wristFF.calculate(wristMotorSim.getAngleRads(), wristMotorSim.getVelocityRadPerSec());
    double volts = pidOutput + feedforward;
    double safeVolts = MathUtil.clamp(volts, -12, 12);

    wristMotorSim.setInputVoltage(safeVolts);
    appliedVoltage = safeVolts;
  }

  @Override
  public void stopWrist() {
    wristMotorSim.setInputVoltage(0.0);
    appliedVoltage = 0.0;
  }

  @Override
  public void resetWristEncoder() {
    wristMotorSim.setState(0.0, 0.0);
  }
}
