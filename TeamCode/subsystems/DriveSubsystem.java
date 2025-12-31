package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants; // Import user constants

/**
 * DriveSubsystem wraps the Pedro Pathing Follower.
 * It handles all robot movement including autonomous path following and teleop
 * control.
 */
public class DriveSubsystem {
    private final Follower follower;
    private final com.qualcomm.robotcore.hardware.DcMotorEx leftFront;
    private final com.qualcomm.robotcore.hardware.DcMotorEx leftRear;
    private final com.qualcomm.robotcore.hardware.DcMotorEx rightFront;
    private final com.qualcomm.robotcore.hardware.DcMotorEx rightRear;

    public DriveSubsystem(HardwareMap hardwareMap) {
        // Initialize the Follower using the createFollower method from the user's
        // Constants class
        this.follower = Constants.createFollower(hardwareMap);

        // Map motors for manual control (Fallback since setTeleOpMovementVectors is
        // missing in this version)
        leftFront = hardwareMap.get(com.qualcomm.robotcore.hardware.DcMotorEx.class, "front_left_motor");
        leftRear = hardwareMap.get(com.qualcomm.robotcore.hardware.DcMotorEx.class, "back_left_motor");
        rightFront = hardwareMap.get(com.qualcomm.robotcore.hardware.DcMotorEx.class, "front_right_motor");
        rightRear = hardwareMap.get(com.qualcomm.robotcore.hardware.DcMotorEx.class, "back_right_motor");

        // Directions are already handled by Follower initialization usually,
        // but if we are writing raw powers, we rely on the configuration.
    }

    /**
     * Updates the Follower. This must be called in the OpMode loop.
     */
    public void update() {
        follower.update();
    }

    public void followPath(PathChain pathChain) {
        follower.followPath(pathChain);
    }

    public void followPath(PathChain pathChain, boolean holdEnd) {
        follower.followPath(pathChain, holdEnd);
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    public Pose getPose() {
        return follower.getPose();
    }

    /**
     * TeleOp drive control (Manual Implementation).
     */
    public void teleopDrive(double xPower, double yPower, double rxPower, boolean fieldCentric) {
        // Run follower update to keep Pose valid for field centric
        // Note: If Follower fights motors, we might need to disable its motor write.
        if (follower.isBusy()) {
            follower.breakFollowing();
        }

        double y = xPower; // Forward (Up on stick is negative usually, but passed in as positive forward?)
        double x = yPower; // Strafe
        double rx = rxPower; // Turn

        // Calculate Field Centric
        if (fieldCentric) {
            double heading = follower.getPose().getHeading();
            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);
            x = rotX;
            y = rotY;
        }

        // Denominator is the largest motor power (absolute value) or 1
        // This ensures all the powers maintain the same ratio, but only when
        // at least one is out of the range [-1, 1]
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double frontLeftPower = (y + x + rx) / denominator;
        double backLeftPower = (y - x + rx) / denominator;
        double frontRightPower = (y - x - rx) / denominator; // Check signs based on MaviUzak or Constants
        double backRightPower = (y + x - rx) / denominator;

        leftFront.setPower(frontLeftPower);
        leftRear.setPower(backLeftPower);
        rightFront.setPower(frontRightPower);
        rightRear.setPower(backRightPower);
    }

    public Follower getFollower() {
        return follower;
    }

    public boolean isBusy() {
        return follower.isBusy();
    }
}
