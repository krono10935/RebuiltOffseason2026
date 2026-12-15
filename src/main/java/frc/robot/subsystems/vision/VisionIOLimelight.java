package frc.robot.subsystems.vision;

import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import frc.lib.limelight.LimelightHelpers;
import frc.lib.math.UnitConversions;
import frc.robot.subsystems.vision.VisionConstants.CamerasConstants;

public class VisionIOLimelight implements VisionIO{

    protected final String cameraName;

    protected Supplier<Pose2d> lastPoseSupplier;

    // Variables for isConnected
    private double lastHeartbeat = -1.0;
    private double lastHeartbeatChangeTime = 0.0;

    /**
     * constructor for the limelight IO
     * @param cameraConstants the constants for the camera containing a transformation from the robot's position
     * @param lastPoseSupplier a supplier for the robot's last pose
     */
    public VisionIOLimelight(CamerasConstants cameraConstants, Supplier<Pose2d> lastPoseSupplier) {
        this.cameraName = cameraConstants.name();
        this.lastPoseSupplier = lastPoseSupplier;

        Transform3d robotToCamera = cameraConstants.ROBOT_TO_CAMERA;
        LimelightHelpers.setCameraPose_RobotSpace(
            cameraName, 
            robotToCamera.getX(),
            -robotToCamera.getY(),// limelight and wpilib disagree about y, wpilib +y is left while limelight +y is right
            robotToCamera.getZ(),
            Units.radiansToDegrees(robotToCamera.getRotation().getX()),
            Units.radiansToDegrees(robotToCamera.getRotation().getY()),
            Units.radiansToDegrees(robotToCamera.getRotation().getZ())
        );
    }

    /**
     * returns a new universal VisionFrame object
     * @return a VisionFrame object
     */
    public VisionFrame getNewFrame(LimelightHelpers.PoseEstimate estimatedPose) {
        if (estimatedPose.tagCount == 0) return VisionFrame.EMPTY;

        double ambiguity = 0.0;
        double avgDistance = estimatedPose.avgTagDist;

        if (estimatedPose.tagCount == 1 && estimatedPose.rawFiducials.length == 1) { // only 1 tag and raw fiducial, take first ambiguity
            ambiguity = estimatedPose.rawFiducials[0].ambiguity;
        } // else ambiguity is 0

        return new VisionFrame(
        true,
        estimatedPose.timestampSeconds,
        estimatedPose.latency,
        new Pose3d(estimatedPose.pose),
        ambiguity,
        avgDistance, 
        estimatedPose.tagCount
        );
    }

    /**
     * helper to check whether the camera is connected
     * @return whether the camera is connected
     */
    private boolean isConnected() {
        double heartbeat = NetworkTableInstance.getDefault().getTable(cameraName).getEntry("hb").getDouble(-1.0);

        double currentTime = Timer.getFPGATimestamp();
        if (heartbeat != lastHeartbeat) {
            lastHeartbeat = heartbeat;
            lastHeartbeatChangeTime = currentTime;
        }

        return (heartbeat != -1 && currentTime - lastHeartbeatChangeTime < VisionConstants.TIMEOUT_SECONDS);
    }

    @Override
    public void updateInputs(VisionInputs inputs) {
        inputs.isConnected = isConnected();
        
        if (!inputs.isConnected) {
            inputs.visionFrames = new VisionFrame[]{VisionFrame.EMPTY};
            inputs.targetIDs = new int[0];
            return;
        }

        inputs.pipelineIndex = (int) Math.round(LimelightHelpers.getCurrentPipelineIndex(cameraName));

        LimelightHelpers.SetRobotOrientation(cameraName, lastPoseSupplier.get().getRotation().getDegrees(), 0, 0, 0, 0, 0);
        
        LimelightHelpers.PoseEstimate estimatedPose = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(cameraName);

        if (estimatedPose == null || !inputs.isEnabled) { // if no estimated pose update or camera is not enabled
            inputs.visionFrames = new VisionFrame[]{VisionFrame.EMPTY};
            inputs.targetIDs = new int[0];
            return;
        }

        List<LimelightHelpers.PoseEstimate> results = (estimatedPose == null) ? List.of() : List.of(estimatedPose);

        inputs.visionFrames = results.stream().map(this::getNewFrame).toArray(VisionFrame[]::new);

        inputs.targetIDs = results
        .stream()
        .filter(r -> r != null && r.rawFiducials != null)
        .flatMap(r -> Arrays.stream(r.rawFiducials))
        .mapToInt(target -> target.id)
        .toArray();

        Logger.recordOutput("VisionIO/Last pose", lastPoseSupplier.get());
    }

    @Override
    public void setPiplineIndex(int index) {
        LimelightHelpers.setPipelineIndex(cameraName, index);
    }
}
