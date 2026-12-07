// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.shooter.hood;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.math.IsNear;
import frc.lib.statemachine.StateMachine;
import frc.lib.statemachine.StateMachine.State;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.GeneralRobotState;

public class HoodSubsystem extends SubsystemBase {

  private boolean isDisabled = false;
  private final HoodIO io;
  private final HoodInputsAutoLogged inputs;

  /** Creates a new HoodSubsystem. */
  public HoodSubsystem() {
    io = switch(Constants.currentMode) {
      case SIM -> new HoodIOSim();
      case REAL -> new HoodIOReal();
      case REPLAY -> new HoodIOReplay();
    };
    
    inputs = new HoodInputsAutoLogged();

  }

  /**
   * command the io to set the wanted hood angle
   * @param angle the wanted angle
   */
  public void setAngle(Rotation2d angle){
    if (isDisabled || !GeneralRobotState.getInstance().getHasIntakeOpened()) return;
    io.setAngle(angle);
  }

  /**
   * commands the io to hold the wanted hood angle
   * @param angle the wanted angle
   */
  public void holdAngle(Rotation2d angle){
    if (isDisabled || !GeneralRobotState.getInstance().getHasIntakeOpened()) return;
    io.holdAngle(angle);
  }

  /**
   * commands the io to stop the hood
   */
  public void stop(){
    io.stop();
  }

  /**
   * @return whether the hood is at goal (within tolerance)
   */
  public boolean isAtGoal(){
    return inputs.isAtGoal;
  }

  /**
   * @return whether the hood is closed (within tolerance)
   */
  public boolean isHoodClosed(){
    return IsNear.isNear(inputs.currentAngle, HoodConstants.HOOD_CLOSE_ANGLE, HoodConstants.ANGLE_TOLERANCE);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(getName(), inputs);
    
    String commandName = getCurrentCommand() == null ? "None" : getCurrentCommand().getName();
    Logger.recordOutput("Hood/Command", commandName);
    Logger.recordOutput("Hood/isDisabled",isDisabled);
  }

  /**
  * @param angleSupplier the wanted angle
  * @return the command the set the hood's angle
  */
  public Command setAngleCommand(Supplier<Rotation2d> angleSupplier){
    return new FunctionalCommand(
      () -> {},
      () -> this.setAngle(angleSupplier.get()), 
      (interrupted) -> {
        if (interrupted){
          this.stop();
        } else {
          this.setAngle(Rotation2d.kZero);
        }
      },
      () -> false,
       this);  }

  /**
   * @param angleSupplier the wanted angle
   * @return the command the hold the hood's angle
   */
  public Command holdAngleCommand(Supplier<Rotation2d> angleSupplier) {
    return new FunctionalCommand(
      () -> {},
      () -> this.holdAngle(angleSupplier.get()), 
      (interrupted) -> {
        if (interrupted){
          this.stop();
        } else {
          this.setAngle(Rotation2d.kZero);
        }
      },
      () -> false,
       this);
    // return Commands.runEnd(() -> this.holdAngle(angleSupplier.get()),()->this.setAngle(Rotation2d.kZero), this).withName("holdHoodAngle");
  }

  /**
  * @return the command to stop the flywheel
  */
  public Command stopCommand() {
    return Commands.run(this::stop, this).withName("stopHood");
  }

  /**
   * a command to disable the hood, sets angle to 0 and stops the motor
   * @return the command to disable the hood
   */
  
  
   public Command disableHoodCommand() {
    StateMachine disableHoodStateMachine = new StateMachine("DisableHood_StateMachine");

    State zeroHoodState = disableHoodStateMachine.addState(setAngleCommand(() -> HoodConstants.HOOD_CLOSE_ANGLE), HoodConstants.ZERO_HOOD_STATE_NAME);

    State stopHoodState = disableHoodStateMachine.addState(stopCommand(), HoodConstants.STOP_HOOD_STATE_NAME);

    disableHoodStateMachine.setInitialState(zeroHoodState);

    zeroHoodState.switchTo(stopHoodState).when(this::isHoodClosed);

    return disableHoodStateMachine;
  }

  /**
   * command used by ShooterSubsystem to toggle if the hood is enabled or disabled
   * @return the command to toggle if the hood is enabled or disabled
   */
  public Command toggleDisableHoodCommand() {
    return Commands.runOnce(()-> {
      isDisabled = !isDisabled;
      if (isDisabled) {
        stop();
      }
    });
  }
}
