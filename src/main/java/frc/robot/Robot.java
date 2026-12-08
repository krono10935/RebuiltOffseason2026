// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.File;

import org.littletonrobotics.conduit.ConduitApi;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.revrobotics.util.StatusLogger;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.dashboard.Elastic;
import frc.lib.subsystem.VirtualSubSystem;
import frc.robot.Constants.Mode;
import frc.robot.subsystems.drivetrain.Drivetrain;
import frc.robot.subsystems.drivetrain.DrivetrainReal;
import frc.robot.subsystems.drivetrain.DrivetrainSysID;
import frc.robot.utils.HubTimingUtil;

public class Robot extends LoggedRobot {

  private Command m_autonomousCommand;

  private Command m_teleopSuperStructre;

  private RobotContainer container;

  public Robot() {

    initializeLogging();

    new Trigger(()-> DriverStation.isDSAttached()).onTrue(new InstantCommand(() -> Elastic.selectTab("Autonomous")));
    CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand().ignoringDisable(true));

    container = RobotContainer.getInstance();

    m_teleopSuperStructre = SuperStructure.getInstance().getCommand();
  }

  private void initializeLogging(){
    SignalLogger.enableAutoLogging(false);
    SignalLogger.stop();

    StatusLogger.disableAutoLogging();
    StatusLogger.stop();

   
     if(!Constants.IS_COMP){
      if (isReal()) {
          Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
          Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
      } else {
          if (Constants.simMode == Mode.SIM) {
            Logger.addDataReceiver(new NT4Publisher());
          } else {
            replayMode();
          }
      }
     } else {
      switch (Constants.currentMode) {
        case REAL:
            if (!Constants.isPit){
              File disk = new File("/U/logs");

              if(disk.exists()){
                  Logger.addDataReceiver(new WPILOGWriter());
              }
              else{
                  Logger.addDataReceiver(new WPILOGWriter("/home/lvuser"));
              }
              
          }
          Logger.addDataReceiver(new NT4Publisher());
          break;

        case SIM:
          // Running a physics simulator, log to NT
          Logger.addDataReceiver(new NT4Publisher());
          break;

        case REPLAY:
          replayMode();
          break;
      }
    }

    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
        case 0 -> "All changes committed";
        case 1 -> "Uncommitted changes";
        default -> "Unknown";
        });


    Logger.start();
  }


  private void replayMode(){
      setUseTiming(false); // Run as fast as possible
      String logPath = LogFileUtil.findReplayLog();
      System.out.println(logPath);
      Logger.setReplaySource(new WPILOGReader(logPath));
      Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
  }

  @Override
  public void robotPeriodic() {
    VirtualSubSystem.virtualperiodic();
    CommandScheduler.getInstance().run();

    var conduit = ConduitApi.getInstance();
    double voltage = conduit.getPDPVoltage();
    for (int i = 0; i < conduit.getPDPChannelCount(); i++){
        Logger.recordOutput("PDH/ChannelPower/" + i, conduit.getPDPChannelCurrent(i) * voltage);
    }
    Logger.recordOutput("PDH/Total Power", conduit.getPDPTotalCurrent() * voltage);
    Logger.recordOutput("Battery Voltage", voltage);
    Logger.recordOutput("drivetrain/estimated pose", GeneralRobotState.getInstance().getEstimatedPose());
    GeneralRobotState.getInstance().getField().setRobotPose(GeneralRobotState.getInstance().getEstimatedPose());

    double matchTime = DriverStation.getMatchTime();

    SmartDashboard.putString("Current Shift", HubTimingUtil.getInstance().checkShift(matchTime).toString());
    SmartDashboard.putNumber("Current Shift Remaining Time", (int)HubTimingUtil.getInstance().getRemainingShiftTime(matchTime));
    SmartDashboard.putNumber("Game Time", (int)matchTime);
    SmartDashboard.putBoolean("Won Autonomous", HubTimingUtil.getInstance().getDidWin());
    SmartDashboard.putBoolean("Is Hub Active", HubTimingUtil.getInstance().checkHubOn(matchTime));
    SmartDashboard.putNumber("Battery Voltage", RobotController.getBatteryVoltage());
    SmartDashboard.putBoolean("Is Intake Open", GeneralRobotState.getInstance().getHasIntakeOpened());
    SmartDashboard.putData("Field", GeneralRobotState.getInstance().getField());
    SmartDashboard.putNumber("Robot Angle", GeneralRobotState.getInstance().getEstimatedPose().getRotation().getDegrees());
    SmartDashboard.putNumber("Robot Velocity X", GeneralRobotState.getInstance().getChassisSpeedsSupplier().get().vxMetersPerSecond);
    SmartDashboard.putNumber("Robot Velocity Y", GeneralRobotState.getInstance().getChassisSpeedsSupplier().get().vyMetersPerSecond);
    SmartDashboard.putNumber("Robot Velocity Omega", GeneralRobotState.getInstance().getChassisSpeedsSupplier().get().omegaRadiansPerSecond);

    HubTimingUtil.getInstance().checkDidWin();
  }

  @Override
  public void robotInit(){
    Drivetrain drivetrain = RobotContainer.getInstance().getDrivetrain();

    if (drivetrain instanceof DrivetrainReal){
      drivetrain.setBrakeMode(false);
    }
  }

  @Override
  public void disabledInit() {

  }

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {
    Drivetrain drivetrain = RobotContainer.getInstance().getDrivetrain();

    if (drivetrain instanceof DrivetrainReal){
      drivetrain.setBrakeMode(true);
    }
  }

  @Override
  public void autonomousInit() {
    m_autonomousCommand = RobotContainer.getInstance().getAutonomousCommand();

    RobotContainer.getInstance().getFlywheel().setDefaultCommand(RobotContainer.getInstance().getShooter().spinDownCommand());

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {
    Drivetrain dt = RobotContainer.getInstance().getDrivetrain();

    RobotContainer.getInstance().getFlywheel().setDefaultCommand(RobotContainer.getInstance().getFlywheel().idle());

    if (dt instanceof DrivetrainReal){
      ((DrivetrainReal)dt).stop();
    } else {
      ((DrivetrainSysID) dt).setDriveVoltageAndSteerController(0);
    }
  }

  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }

    HubTimingUtil.getInstance().checkDidWin();

    if (m_teleopSuperStructre != null) {
      CommandScheduler.getInstance().schedule(m_teleopSuperStructre);
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {
    // RobotContainer.getInstance().getDrivetrain().setBrakeMode(false);
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}
}