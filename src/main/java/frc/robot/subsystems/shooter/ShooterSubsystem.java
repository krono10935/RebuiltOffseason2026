package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import java.util.function.BooleanSupplier;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.lib.statemachine.StateMachine;
import frc.lib.statemachine.StateMachine.State;
import frc.robot.GeneralRobotState;
import frc.robot.subsystems.drivetrain.constants.SysIDConstants;
import frc.robot.subsystems.shooter.ShotCalculator.ShootingParameters;
import frc.robot.subsystems.shooter.ShotCalculator.ValidityState;
import frc.robot.subsystems.shooter.flywheel.FlywheelConstants;
import frc.robot.subsystems.shooter.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.shooter.hood.HoodSubsystem;

public class ShooterSubsystem extends SubsystemBase {
    /** flywheel controller */
    private final FlywheelSubsystem flywheel;

    /** hood controller */
    private final HoodSubsystem hood;

    /** one instance for all shooting parameters, gets updated in periodic() */
    private ShootingParameters params;

    /** the flywheel duty cycle LoggedNetworkNumber */
    public LoggedNetworkNumber flywheelSpeedDutyCycle;

    public ShooterSubsystem(FlywheelSubsystem flywheel, HoodSubsystem hood) {
        this.flywheel = flywheel;
        this.hood = hood;

        flywheelSpeedDutyCycle = new LoggedNetworkNumber("/Tuning/Shooter/flywheel speed duty cycle", 0);
    }

    public FlywheelSubsystem getFlywheel() {
        return flywheel;
    }

    public HoodSubsystem getHood() {
        return hood;
    }

    /**
     * @return basic shoot command using duty cycles (not used in tournament)
     */
    public Command basicShootCommand(){
        return flywheel.basicSpinUpCommand(() -> flywheelSpeedDutyCycle.get());
    }

    /**
     * disables the basic shooter (no hood control)
     * @return the command to disable the shooter in basic mode
     */
    public Command disableBasicShooterCommand() {
        return flywheel.stopCommand();
    }

    /**
     * Stops both the flywheel and the hood.
     * @return the command to stop the flywheel and hood (sets the hood angle to zero)
     */
    public Command disableShooterCommand() {
        Command disableShooter = Commands.parallel(
            flywheel.stopCommand().asProxy(), // copies the command as a proxy so the "disableShooter" commands doesn't inherit it's requirements
            hood.disableHoodCommand()
        ).withName("DisableShooterCommand");

        disableShooter.addRequirements(this);

        return disableShooter;
    }

    /**
     * @return the command to shoot
     */
    public Command shootCommand(){

        // TODO: integrate other parts of the robot like the kicker, indexer, and intake.

        // State Machine for setting the hood angle
        StateMachine setHoodAngleStateMachine = new StateMachine("SetHoodAngle_StateMachine");

        // create the custom commands for the custom parameters
        Command setAngleCommand =  hood.setAngleCommand (() -> params.hoodAngle());
        Command holdAngleCommand = hood.setAngleCommand(() -> params.hoodAngle());

        // initiate set and hold angle states
        State setAngleState =  setHoodAngleStateMachine.addState(setAngleCommand,  ShooterConstants.SET_ANGLE_STATE_NAME);
        State holdAngleState = setHoodAngleStateMachine.addState(holdAngleCommand, ShooterConstants.HOLD_ANGLE_STATE_NAME);

        // start off by setting the angle quickly
        setHoodAngleStateMachine.setInitialState(setAngleState);

        // set the state to the hold angle state (slower, more accurate PID) when the hood is close enough to the goal
        setAngleState.switchTo(holdAngleState).when(hood::isAtGoal); 

        // State Machine for setting the flywheel speed
        StateMachine setFlywheelSpeedStateMachine = new StateMachine("SetFlywheelSpeed_StateMachine");
        
        // create the custom commands for the custom parameters
        Command setSpeedCommand =  flywheel.spinUpCommand   (() -> params.flywheelSpeed());
        Command holdSpeedCommand = flywheel.spinUpCommand(() -> params.flywheelSpeed());
        
        // initiate set and hold speed states
        State setSpeedState =  setFlywheelSpeedStateMachine.addState(setSpeedCommand,  ShooterConstants.SET_SPEED_STATE_NAME);
        State holdSpeedState = setFlywheelSpeedStateMachine.addState(holdSpeedCommand, ShooterConstants.HOLD_SPEED_STATE_NAME);

        // start off by setting the speed quickly
        setFlywheelSpeedStateMachine.setInitialState(setSpeedState);

        // set the state to the hold speed state (slower, more accurate PID) when the flywheel is close enough to the goal
        setSpeedState.switchTo(holdSpeedState).when(flywheel::isAtGoal);

        Command setFlywheelSpeedStateMachineCommand = setFlywheelSpeedStateMachine.finallyDo(flywheel::stop);
        Command setHoodAngleStateMachineCommand = setHoodAngleStateMachine.finallyDo(() -> CommandScheduler.getInstance().schedule(hood.disableHoodCommand()));

        // create a custom command that runs both the flywheel speed's command and the hood angle's command
        Command setHoodAndFlywheelCommand = Commands.parallel(
            setHoodAngleStateMachineCommand,
            setFlywheelSpeedStateMachineCommand
            ).withName("SetHoodAndFlywheelCommand");

        setHoodAndFlywheelCommand.addRequirements(this);

        return setHoodAndFlywheelCommand;
    }

    public ShootingParameters getParams() {
        return params;
    }

    @Override
    public void periodic() {
        params = ShotCalculator.getInstance().getParameters(GeneralRobotState.getInstance().getEstimatedPose(), GeneralRobotState.getInstance().getChassisSpeedsSupplier().get()); // TODO: use RobotState class to get these params after it is implemented.

        Logger.recordOutput("Shooter/Command", this.getCurrentCommand() == null ? "None" : this.getCurrentCommand().getName());
        Logger.recordOutput("Shooter/shot parameters", params);

        SmartDashboard.putBoolean("Hub ready", isReadyToShoot(() ->false).getAsBoolean());
        SmartDashboard.putBoolean("Delivery ready", isReadyToShoot(() ->true).getAsBoolean());
    }

   /**
    * checks whether the shooter is ready to shoot
    * @return if the shooter is ready to shoot
    */
    public Trigger isReadyToShoot(BooleanSupplier isDelivery){
        return new Trigger(
            ()-> {

                boolean canShoot = (isDelivery.getAsBoolean()) ? true : params.validityState() == ValidityState.VALID;

                boolean isReady = flywheel.isAtGoal() && hood.isAtGoal() 
                && GeneralRobotState.getInstance().getHasIntakeOpened() 
                && canShoot;
                
                Logger.recordOutput("IsReadyToShoot", isReady);
                return isReady;
            }
        );
    }

    public Command deliveryCommand(){
        Command cmd = Commands.parallel(
            hood.setAngleCommand(() -> Rotation2d.fromDegrees(45)).andThen(hood.disableHoodCommand()),
            flywheel.spinUpCommand(() -> 30.0)
        ).finallyDo(flywheel::spinDown);
        cmd.addRequirements(this);
        return cmd; 
    }


    /**
     * a command to toggle whether the shooter is enabled or disabled
     * @return the command to toggle whether the shooter is enabled or disabled
     */
    public Command toggleDisableShooter(){
        return flywheel.toggleDisableFlywheelCommand().alongWith(hood.toggleDisableHoodCommand());
    }

    public Command spinDownCommand(){

        Command cmd = Commands.run(this::spinDown).alongWith((hood.setAngleCommand(() -> Rotation2d.kZero).until(hood::isAtGoal)));
        cmd.addRequirements(this);
        return cmd;
    }

    // private void spinDown(){
    //     flywheel.spinUp(FlywheelConstants.IDLE_FLYWHEEL_SPEED_MPS);
    // }
}


