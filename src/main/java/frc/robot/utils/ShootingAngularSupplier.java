package frc.robot.utils;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.lib.field.AllianceFlipUtil;
import frc.robot.FieldConstants;
import frc.robot.GeneralRobotState;
import frc.robot.FieldConstants.LeftBump;
import frc.robot.FieldConstants.RightBump;
import frc.robot.subsystems.shooter.ShooterSubsystem;

public class ShootingAngularSupplier implements Supplier<Rotation2d>{
    private final ShooterSubsystem shooter;

    public ShootingAngularSupplier(ShooterSubsystem shooter){
        this.shooter = shooter;
    }


    @Override
    public Rotation2d get() {
        

        if (isDelivery()){
            return getDelivery();
        } else {
            return getHub();
        }
    }

    @AutoLogOutput
    public boolean isDelivery(){
        Pose2d robotPose = GeneralRobotState.getInstance().getEstimatedPose();
        double x = robotPose.getX();

        boolean isDelivery = FieldConstants.blueLineMeters < x && x < FieldConstants.redLineMeters;

        Logger.recordOutput("IsDelivery", isDelivery);

        return !isDelivery;
    }
                  
    private Rotation2d getHub() {
        return shooter.getParams().robotAngle();
    }
        
    @AutoLogOutput
    private Rotation2d getDelivery() {
        Pose2d robotPose = GeneralRobotState.getInstance().getEstimatedPose();
        
        if (robotPose.getY() < FieldConstants.fieldWidth / 2){
            return calculateRobotAngleToPosition(AllianceFlipUtil.apply(RightBump.center), robotPose);
        } else {
            return calculateRobotAngleToPosition(AllianceFlipUtil.apply(LeftBump.center), robotPose);
        }
    }

    private Rotation2d calculateRobotAngleToPosition(Translation2d translation, Pose2d robotPose){
        return translation.minus(robotPose.getTranslation()).getAngle();
    }

}