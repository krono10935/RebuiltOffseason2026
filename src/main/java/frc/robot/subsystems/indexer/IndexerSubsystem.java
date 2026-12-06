// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.indexer;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class IndexerSubsystem extends SubsystemBase {

  private boolean isDisabled = false;
  private final IndexerIO io;
  private final IndexerInputsAutoLogged inputs;
  
  /** Creates a new Indexer. */
  public IndexerSubsystem() {
    io = switch(Constants.currentMode) {
        case SIM -> new IndexerIOSim();
        case REAL -> new IndexerIOCTRE();
        case REPLAY -> new IndexerIOReplay();
    };
    inputs = new IndexerInputsAutoLogged();
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(getName(), inputs);
    Logger.recordOutput("Indexer/isDisabled",isDisabled);
    Logger.recordOutput("Indexer/Command", getCurrentCommand() == null ? "None" : getCurrentCommand().getName());
  }

  /**
   * tell the hardware to deactivate
   */
  public void stop(){
    io.stop();
  }

  /**
   * tell the hardware to spin forward
   */
  public void spinForward(){
    if (isDisabled) return;
    io.setDutyCycle(IndexerConstants.DUTY_CYCLE_FORWARD);
  }

  /**
   * tell the hardware to spin backward
   */
  public void spinBackward(){
    if (isDisabled) return;
    io.setDutyCycle(IndexerConstants.DUTY_CYCLE_BACKWARD);
  }

  /**
   * get the indexer speed in units of RPS
   * @return indexer speed in RPS
   */
  public double getSpeedRPS(){
    return inputs.speedRPS;
  }

  /**
   * get the temperature of the motors in celsius
   * @return motors temperature in celsius
   */
  public double[] getTempCel(){
    return inputs.tempCel.clone();
  }





   /**
   * A command that turns off the indexer
   * @return A command that turns off the indexer
   */
  public Command turnOffIndexer(){
    return Commands.run(
      this::stop,
      this
    );
  }


  /**
   * A command that spins backwards the indexer
   * @return A command that spins backwards the indexer
   */
  public Command reverseIndexer(){
    return Commands.run(
      this::spinBackward,
      this
    ).finallyDo(this::stop);
  }


  /**
   * A command that spins forwards the indexer
   * @return A command that spins forwards the indexer
   */
  public Command turnOnIndexer(){
    return Commands.run(
      this::spinForward,
      this
    ).finallyDo(this::stop);
  }

  public Command toggleDisableIndexer() {return Commands.runOnce(()-> {
    isDisabled = !isDisabled; 
    if (isDisabled) stop();
  });}
}
