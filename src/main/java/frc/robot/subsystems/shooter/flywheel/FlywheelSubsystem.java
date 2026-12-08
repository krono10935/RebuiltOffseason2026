// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.shooter.flywheel;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

public class FlywheelSubsystem extends SubsystemBase {
  /** whether the flywheel is disabled (controlled by ControlScheme)*/
  private boolean isDisabled = false;
  /** the flywheel's IO */
  private final FlywheelIO io;
  /** the inputs object for the flywheel */
  private final FlywheelInputsAutoLogged inputs;

  /** the SysId routine for the flywheel */
  private SysIdRoutine flywheelRoutine;

  public FlywheelSubsystem() {
    io = switch(Constants.currentMode) {
      case SIM -> new FlywheelIOSim();
      case REAL -> new FlywheelIOReal();
      case REPLAY -> new FlywheelIOReplay();
    };

    inputs = new FlywheelInputsAutoLogged();

    this.flywheelRoutine = new SysIdRoutine(
    new SysIdRoutine.Config(
        Units.Volts.per(Units.Second).of(FlywheelConstants.VOLT_RAMP_RATE),
        Volts.of(FlywheelConstants.VOLT),
        Second.of(FlywheelConstants.TIMEOUT),
        (state) -> Logger.recordOutput("SysIdTestState", state.toString())
    ),
    new SysIdRoutine.Mechanism(
        (volt) -> setVoltage(volt.baseUnitMagnitude()),
        null,
        this
    )
    );
  }

   /**
   * commands the io to set the wanted flywheel speed
   * @param mps the wanted speed in meters/second
   */
  public void spinUp(double mps){
    if (isDisabled) return;
    io.spinUp(mps);
  }

  /**
   * command the io to hold the wanted flywheel speed
   * @param mps the wanted speed in meters/second
   */
  private void holdSpeed(double mps){
    if (isDisabled) return;
    io.holdSpeed(mps);
  }

  /**
   * commands the io to set the wanted flywheel speed dutycycle
   * @param dutyCycle the wanted duty cycle
   */
  private void basicSpinUp(double dutyCycle){
    if (isDisabled) return;
    io.basicSpinUp(dutyCycle);
  }

  private void setVoltage(double voltage) {
      if (isDisabled) return;
      io.setVoltage(voltage);
  }

  /**
   * commands the io to stop the flywheel
   */
  public void stop(){
    io.stop();
  }

  /**
   * commands the io to spin down the flywheel (set to idle speed)
   */
  public void spinDown() {
    spinUp(FlywheelConstants.IDLE_FLYWHEEL_SPEED_MPS);
  }

  /**
   * @return the current flywheel speed in meters/second
   */
  public double getSpeed(){
    return inputs.speedMPS;
  }

  /**
   * @return whether the flywheel is at the goal's speed +- tolerance
   */
  public boolean isAtGoal()
  {
    return inputs.isAtGoal;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(getName(), inputs);

    String commandName = getCurrentCommand() == null ? "None" : getCurrentCommand().getName();

    Logger.recordOutput("Flywheel/Command", commandName);
    Logger.recordOutput("Flywheel/isDisabled",isDisabled);
  }

  /**
   * @param mps the wanted speed in meters/second
   * @return the command the set the flywheel's speed
   */
  public Command spinUpCommand(Supplier<Double> mpsSupplier){
    return new FunctionalCommand(() -> {}, () -> this.spinUp(mpsSupplier.get()),(fin) -> this.stop(),() -> false, this).withName("spinUpFlywheel");
  }

  /**
   * @param mps the wanted speed in meters/second
   * @return the command the hold the flywheel's speed
   */
  public Command holdSpeedCommand(Supplier<Double> mpsSupplier){
    return Commands.runEnd(() -> this.holdSpeed(mpsSupplier.get()),this::stop, this).withName("holdFlywheelSpeed");
  }

  /**
   * spinUpCommand but dutycycle
   * @param dutyCycleSupplier the supplier for the duty cycle
   * @return the command for the basic spin up
   */
  public Command basicSpinUpCommand(Supplier<Double> dutyCycleSupplier){
    return Commands.run(() -> this.basicSpinUp(dutyCycleSupplier.get()), this).withName("basicSpinUpFlywheel");
  }
    
  /**
   * @return the command to stop the flywheel
   */
  public Command stopCommand(){
    return Commands.run(this::stop, this).withName("stopFlywheel");
  }

  /**
   * Factory for the Quasistatic Flywheel command
   * @param direction Apply the test forward or backward
   * @return A command to apply the sysID test
   */
   public Command sysIdQuasistaticSpin(SysIdRoutine.Direction direction) {
      return flywheelRoutine.quasistatic(direction);
   }

  /**
   * Factory for the Dynamic Flywheel command
   * @param direction Apply the test forward or backward
   * @return A command to apply the sysID test
   */
   public Command sysIdDynamicSpin(SysIdRoutine.Direction direction) {
      return flywheelRoutine.dynamic(direction);
   }

  /**
   * command used by ShooterSubsystem to toggle if the flywheel is enabled or disabled
   * @return the command to toggle if the flywheel is enabled or disabled
   */
  public Command toggleDisableFlywheelCommand() {
    return Commands.runOnce(()-> {
      isDisabled = !isDisabled;
      if (isDisabled) {
        stop();
      }
    });
  }

  public Command idleCommand() {
  return Commands.run(this::spinDown, this).withName("idleFlywheel");
  }
}
