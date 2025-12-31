package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class ShooterSubsystem {
    private final DcMotorEx shooterUst;
    private final DcMotorEx shooterAlt;
    private final com.qualcomm.robotcore.hardware.VoltageSensor voltageSensor;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        shooterUst = hardwareMap.get(DcMotorEx.class, "shooter_ust");
        shooterAlt = hardwareMap.get(DcMotorEx.class, "shooter_alt");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Configuration from MaviUzak setup
        shooterUst.setDirection(DcMotor.Direction.REVERSE);
        shooterAlt.setDirection(DcMotor.Direction.FORWARD); // Default

        // Set Zero Power Behavior to BRAKE as requested
        shooterUst.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterAlt.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Top motor uses encoder
        shooterUst.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Bottom motor runs without encoder (cable disconnected)
        shooterAlt.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // PIDF Coefficients - Retuned
        // F=10 was too low (couldn't reach target). P=300 was too high (oscillation).
        // Standard GoBilda/Matrix usually works well with F=12-14, P=20-50.
        // Trying P=50, F=13.5 to help reach 1450.
        PIDFCoefficients pidf = new PIDFCoefficients(300, 0, 0, 13.5);
        shooterUst.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        shooterAlt.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        // No PIDF for bottom motor (RUN_WITHOUT_ENCODER)
    }

    public void setShooterVelocity(double velocity) {
        shooterUst.setVelocity(velocity);
        shooterAlt.setVelocity(velocity);

        // Estimate power for bottom motor based on velocity
        // Adjusted divider 2700 -> 2600 to give *slightly* more power to bottom
        // This helps ensure bottom doesn't "drag" the top motor down.
        double nominalPower = velocity / 2600.0;

        // Voltage Compensation
        // Scale power based on 12.5V reference to maintain consistency
        double currentVoltage = voltageSensor.getVoltage();
        double compensatedPower = nominalPower * (12.5 / currentVoltage);

        // Clamp power to 1.0
        if (compensatedPower > 1.0)
            compensatedPower = 1.0;
        else if (compensatedPower < 0)
            compensatedPower = 0;

        shooterAlt.setPower(compensatedPower);
    }

    public void stop() {
        shooterUst.setVelocity(0);
        shooterAlt.setPower(0);
    }

    public double getTopVelocity() {
        return shooterUst.getVelocity();
    }

    public double getBottomVelocity() {
        // Encoder not connected, return 0 or estimated
        return 0;
    }

    public double getBottomPower() {
        return shooterAlt.getPower();
    }

    private final com.qualcomm.robotcore.util.ElapsedTime stabilityTimer = new com.qualcomm.robotcore.util.ElapsedTime();

    public boolean isStabilityReached(double targetVelocity, double tolerance, double requiredTimeMs) {
        double topError = Math.abs(getTopVelocity() - targetVelocity);

        // Only check Top Motor (Bottom has no encoder)
        if (topError <= tolerance) {
            // If timer has passed the required time, we are stable
            if (stabilityTimer.milliseconds() >= requiredTimeMs) {
                return true;
            }
        } else {
            // Not within tolerance, reset timer
            stabilityTimer.reset();
        }
        return false;
    }

    /**
     * Legacy simple check
     */
    public boolean isAtTargetVelocity(double targetVelocity, double tolerance) {
        double topError = Math.abs(getTopVelocity() - targetVelocity);
        return topError < tolerance;
    }
}
