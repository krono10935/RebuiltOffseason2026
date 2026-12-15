// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake.roller;

import org.littletonrobotics.junction.Logger;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkAnalogSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.Faults;
import com.revrobotics.spark.SparkBase.Warnings;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkLowLevel.PeriodicStatus0;
import com.revrobotics.spark.SparkLowLevel.PeriodicStatus4;
import com.revrobotics.spark.SparkLowLevel.PeriodicStatus6;

public class RollerIORev implements RollerIO {
  private final SparkMax motorOne;
  private final SparkMax motorTwo;

  /** Creates a new RollerIORev. (skebob)*/
  public RollerIORev() {
    motorOne = new SparkMax(RollerConstants.MOTOR_ONE_CANID, MotorType.kBrushless);
    motorTwo = new SparkMax(RollerConstants.MOTOR_TWO_CANID, MotorType.kBrushless);

    motorOne.configure(RollerConstants.getLeadConfig(), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    motorTwo.configure(RollerConstants.getLeadConfig().inverted(true), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }



  @Override
  public void setDutyCycle(double dutyCycle) {
    motorOne.getClosedLoopController().setSetpoint(dutyCycle, ControlType.kDutyCycle);
    motorTwo.getClosedLoopController().setSetpoint(dutyCycle, ControlType.kDutyCycle);
  }

  @Override
  public void stop() {
    motorOne.stopMotor();
    motorTwo.stopMotor();
  }

  @Override
  public void updateInputs(RollerInputs inputs) {
    inputs.motorOneTemperatureC = motorOne.getMotorTemperature();
    inputs.motorTwoTemperatureC = motorTwo.getMotorTemperature();

    inputs.speedMPS = motorOne.getEncoder().getVelocity();

    logMotorDiagnostics("Roller/MotorOne/", motorOne);
    logMotorDiagnostics("Roller/MotorTwo/", motorTwo);
  }

  /**
   * Logs everything the SPARK MAX reports about itself under the given key prefix.
   *
   * <p>A SPARK only sends a status frame after one of its signals has been asked for, so reading all
   * of these turns on every status frame for this motor and adds CAN traffic.
   *
   * @param prefix The log key prefix, ending with a slash.
   * @param motor The motor to log.
   */
  private static void logMotorDiagnostics(String prefix, SparkMax motor) {
    // Device info
    Logger.recordOutput(prefix + "DeviceId", motor.getDeviceId());
    Logger.recordOutput(prefix + "MotorType", motor.getMotorType());
    Logger.recordOutput(prefix + "Firmware", motor.getFirmwareString());
    Logger.recordOutput(prefix + "IsFollower", motor.isFollower());

    // Power and temperature
    double busVoltage = motor.getBusVoltage();
    // REVLib's error for the bus voltage read just above: kOk means the read succeeded
    Logger.recordOutput(prefix + "LastError", motor.getLastError());
    double appliedOutput = motor.getAppliedOutput();
    Logger.recordOutput(prefix + "BusVoltage", busVoltage);
    Logger.recordOutput(prefix + "AppliedOutput", appliedOutput);
    Logger.recordOutput(prefix + "AppliedVoltage", appliedOutput * busVoltage);
    Logger.recordOutput(prefix + "OutputCurrentAmps", motor.getOutputCurrent());
    Logger.recordOutput(prefix + "TemperatureC", motor.getMotorTemperature());

    // Inversion and heartbeat lock have no getter, so they come from the raw status 0 frame
    PeriodicStatus0 status0 = motor.getPeriodicStatus0();
    if (status0 != null) {
      Logger.recordOutput(prefix + "Inverted", status0.inverted);
      // Logger.recordOutput(prefix + "PrimaryHeartbeatLock", status0.primaryHeartbeatLock);
    }

    // // Limits
    // Logger.recordOutput(prefix + "Limits/ForwardLimitSwitchPressed", motor.getForwardLimitSwitch().isPressed());
    // Logger.recordOutput(prefix + "Limits/ReverseLimitSwitchPressed", motor.getReverseLimitSwitch().isPressed());
    Logger.recordOutput(prefix + "Limits/ForwardSoftLimitReached", motor.getForwardSoftLimit().isReached());
    Logger.recordOutput(prefix + "Limits/ReverseSoftLimitReached", motor.getReverseSoftLimit().isReached());

    // Faults and warnings
    Logger.recordOutput(prefix + "HasActiveFault", motor.hasActiveFault());
    Logger.recordOutput(prefix + "HasStickyFault", motor.hasStickyFault());
    Logger.recordOutput(prefix + "HasActiveWarning", motor.hasActiveWarning());
    Logger.recordOutput(prefix + "HasStickyWarning", motor.hasStickyWarning());
    logFaults(prefix + "Faults/", motor.getFaults());
    logFaults(prefix + "StickyFaults/", motor.getStickyFaults());
    logWarnings(prefix + "Warnings/", motor.getWarnings());
    logWarnings(prefix + "StickyWarnings/", motor.getStickyWarnings());

    // Built-in encoder. No position conversion factor is set, so position is in motor rotations;
    // velocity uses the conversion factor from RollerConstants, so it is roller surface speed in m/s.
    Logger.recordOutput(prefix + "Encoder/PositionRotations", motor.getEncoder().getPosition());
    Logger.recordOutput(prefix + "Encoder/VelocityMPS", motor.getEncoder().getVelocity());

    // Sensors on the data port (zero when nothing is plugged in)
    // SparkAnalogSensor analog = motor.getAnalog();
    // Logger.recordOutput(prefix + "Analog/Voltage", analog.getVoltage());
    // Logger.recordOutput(prefix + "Analog/Position", analog.getPosition());
    // Logger.recordOutput(prefix + "Analog/Velocity", analog.getVelocity());

    // SparkAbsoluteEncoder absoluteEncoder = motor.getAbsoluteEncoder();
    // Logger.recordOutput(prefix + "AbsoluteEncoder/Position", absoluteEncoder.getPosition());
    // Logger.recordOutput(prefix + "AbsoluteEncoder/Velocity", absoluteEncoder.getVelocity());

    // These have no usable getter (getAlternateEncoder() would turn off the limit switch inputs),
    // so they come from the raw status frames and are skipped until the frame has arrived
    // PeriodicStatus4 status4 = motor.getPeriodicStatus4();
    // if (status4 != null) {
    //   Logger.recordOutput(prefix + "AlternateEncoder/Position", status4.externalOrAltEncoderPosition);
    //   Logger.recordOutput(prefix + "AlternateEncoder/Velocity", status4.externalOrAltEncoderVelocity);
    // }
    // PeriodicStatus6 status6 = motor.getPeriodicStatus6();
    // if (status6 != null) {
    //   Logger.recordOutput(prefix + "AbsoluteEncoder/UnadjustedDutyCycle", status6.unadjustedDutyCycle);
    //   Logger.recordOutput(prefix + "AbsoluteEncoder/DutyCyclePeriod", status6.dutyCyclePeriod);
    //   Logger.recordOutput(prefix + "AbsoluteEncoder/NoSignal", status6.dutyCycleNoSignal);
    // }

    // Closed loop controller
    SparkClosedLoopController controller = motor.getClosedLoopController();
    Logger.recordOutput(prefix + "ClosedLoop/ControlType", controller.getControlType());
    Logger.recordOutput(prefix + "ClosedLoop/Setpoint", controller.getSetpoint());
    Logger.recordOutput(prefix + "ClosedLoop/IsAtSetpoint", controller.isAtSetpoint());
    Logger.recordOutput(prefix + "ClosedLoop/SelectedSlot", controller.getSelectedSlot());
    Logger.recordOutput(prefix + "ClosedLoop/IAccum", controller.getIAccum());
    // Logger.recordOutput(prefix + "ClosedLoop/MAXMotionSetpointPosition", controller.getMAXMotionSetpointPosition());
    // Logger.recordOutput(prefix + "ClosedLoop/MAXMotionSetpointVelocity", controller.getMAXMotionSetpointVelocity());
  }

  /**
   * Logs each fault flag and the raw fault bits.
   *
   * @param prefix The log key prefix, ending with a slash.
   * @param faults The faults to log.
   */
  private static void logFaults(String prefix, Faults faults) {
    Logger.recordOutput(prefix + "Other", faults.other);
    Logger.recordOutput(prefix + "MotorType", faults.motorType);
    Logger.recordOutput(prefix + "Sensor", faults.sensor);
    Logger.recordOutput(prefix + "CAN", faults.can);
    Logger.recordOutput(prefix + "Temperature", faults.temperature);
    Logger.recordOutput(prefix + "GateDriver", faults.gateDriver);
    Logger.recordOutput(prefix + "EscEeprom", faults.escEeprom);
    Logger.recordOutput(prefix + "Firmware", faults.firmware);
    Logger.recordOutput(prefix + "RawBits", faults.rawBits);
  }

  /**
   * Logs each warning flag and the raw warning bits.
   *
   * @param prefix The log key prefix, ending with a slash.
   * @param warnings The warnings to log.
   */
  private static void logWarnings(String prefix, Warnings warnings) {
    Logger.recordOutput(prefix + "Brownout", warnings.brownout);
    Logger.recordOutput(prefix + "Overcurrent", warnings.overcurrent);
    Logger.recordOutput(prefix + "EscEeprom", warnings.escEeprom);
    Logger.recordOutput(prefix + "ExtEeprom", warnings.extEeprom);
    Logger.recordOutput(prefix + "Sensor", warnings.sensor);
    Logger.recordOutput(prefix + "Stall", warnings.stall);
    Logger.recordOutput(prefix + "HasReset", warnings.hasReset);
    Logger.recordOutput(prefix + "Other", warnings.other);
    Logger.recordOutput(prefix + "RawBits", warnings.rawBits);
  }

}
