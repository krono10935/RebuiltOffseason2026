package frc.robot.utils;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.FieldConstants;
import frc.robot.GeneralRobotState;
import frc.robot.subsystems.shooter.ShooterSubsystem;

public class ShootingAngularSupplier implements Supplier<Rotation2d>{
    private final ShooterSubsystem shooter;

    public ShootingAngularSupplier(ShooterSubsystem shooter){
        this.shooter = shooter;
    }


    @Override
    public Rotation2d get() {
        Pose2d robotPose = GeneralRobotState.getInstance().getEstimatedPose();
        double x = robotPose.getX();

        if (FieldConstants.blueLineMeters < x && x < FieldConstants.redLineMeters){
            return getDelivery(robotPose);
        } else {
            return getHub(robotPose);
        }
    }
                  
    private Rotation2d getHub(Pose2d robotPose) {


    }
            
    private Rotation2d getDelivery(Pose2d robotPose) {
        
    }

g}