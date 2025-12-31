package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class ShooterSubsystem {
    private final DcMotorEx shooterUst;
    private final DcMotorEx shooterAlt;
    private final com.qualcomm.robotcore.hardware.VoltageSensor voltageSensor;

    // Approximate Max Velocity in Ticks/Sec (Tuned for GoBilda/Matrix)
    // If 1400 is roughly 50-60% power, max is maybe ~2500.
    // Increasing this divider will REDUCE power for same velocity.
    // Decreasing this divider will INCREASE power.
    private static final double MAX_VELOCITY_TPS = 2200.0; // Aggressive estimate

    public ShooterSubsystem(HardwareMap hardwareMap) {
        shooterUst = hardwareMap.get(DcMotorEx.class, "shooter_ust");
        shooterAlt = hardwareMap.get(DcMotorEx.class, "shooter_alt");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Configuration
        shooterUst.setDirection(DcMotor.Direction.REVERSE);
        shooterAlt.setDirection(DcMotor.Direction.FORWARD);

        // Open Loop - No internal PIDF limits
        shooterUst.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterAlt.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Zero Power Behavior
        shooterUst.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // Let it coast for smoother shots? Or Brake?
        // User requested BRAKE in example, but COAST is often better for shooters to
        // avoid sudden stops.
        // Let's stick to BRAKE if that's what hardware supports best, or FLOAT for
        // efficiency.
        // Reverting to BRAKE to match user's previous config for safety.
        shooterUst.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterAlt.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setShooterVelocity(double targetVelocity) {
        // Calculate Feedforward Power
        // Power = TargetVelocity / estimatedMaxVelocity
        double targetPower = targetVelocity / MAX_VELOCITY_TPS;

        // Voltage Compensation (Nominal 12.5V)
        double currentVoltage = voltageSensor.getVoltage();
        double compensatedPower = targetPower * (12.5 / currentVoltage);

        // Clamp
        if (compensatedPower > 1.0)
            compensatedPower = 1.0;
        if (compensatedPower < 0)
            compensatedPower = 0;

        // Apply to BOTH motors directly
        // This ensures maximum acceleration (jumping to voltage)
        shooterUst.setPower(compensatedPower);
        shooterAlt.setPower(compensatedPower); // Giving equal power to bottom motor now
    }

    public void stop() {
        shooterUst.setPower(0);
        shooterAlt.setPower(0);
    }

    public double getTopVelocity() {
        return shooterUst.getVelocity();
    }

    public double getBottomVelocity() {
        return 0; // No encoder on bottom
    }

    public double getBottomPower() {
        return shooterAlt.getPower();
    }

    private final ElapsedTime stabilityTimer = new ElapsedTime();

    public boolean isStabilityReached(double targetVelocity, double tolerance, double requiredTimeMs) {
        // Even in Open Loop, we can read the encoder to know when we are ready
        double currentVelocity = getTopVelocity();
        double error = Math.abs(currentVelocity - targetVelocity);

        if (error <= tolerance) {
            if (stabilityTimer.milliseconds() >= requiredTimeMs) {
                return true;
            }
        } else {
            stabilityTimer.reset();
        }
        return false;
    }

    // Legacy support
    public boolean isAtTargetVelocity(double targetVelocity, double tolerance) {
        return Math.abs(getTopVelocity() - targetVelocity) < tolerance;
    }
}
