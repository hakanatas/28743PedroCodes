package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

public class VisionSubsystem {
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private boolean isWebcam = true; // Default to true

    public VisionSubsystem(HardwareMap hardwareMap) {
        aprilTagProcessor = AprilTagProcessor.easyCreateWithDefaults();

        try {
            WebcamName webcamName = hardwareMap.get(WebcamName.class, "Webcam 1");
            visionPortal = VisionPortal.easyCreateWithDefaults(webcamName, aprilTagProcessor);
            isWebcam = true;
        } catch (Exception e) {
            // Fallback to internal camera if webcam not found
            visionPortal = VisionPortal.easyCreateWithDefaults(BuiltinCameraDirection.BACK, aprilTagProcessor);
            isWebcam = false;
        }
    }

    public List<AprilTagDetection> getDetections() {
        return aprilTagProcessor.getDetections();
    }

    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    public void resume() {
        if (visionPortal != null && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            visionPortal.resumeStreaming();
        }
    }

    public void stopStreaming() {
        if (visionPortal != null) {
            visionPortal.stopStreaming();
        }
    }

    /**
     * Disables the AprilTag processor to save CPU when not needed.
     */
    public void disableProcessor() {
        if (visionPortal != null && aprilTagProcessor != null) {
            visionPortal.setProcessorEnabled(aprilTagProcessor, false);
        }
    }

    /**
     * Enables the AprilTag processor.
     */
    public void enableProcessor() {
        if (visionPortal != null && aprilTagProcessor != null) {
            visionPortal.setProcessorEnabled(aprilTagProcessor, true);
        }
    }
}
