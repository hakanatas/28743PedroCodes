package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class IntakeSubsystem {
    private final DcMotor intake;
    private final DcMotor feeder;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        feeder = hardwareMap.get(DcMotor.class, "feeder");

        intake.setDirection(DcMotor.Direction.REVERSE);
        // Feeder direction might be default or reverse, checking MaviUzak...
        // MaviUzak: intake.setDirection(DcMotor.Direction.REVERSE);
        // Feeder wasn't explicitly reversed in setup(), but good to check.
        // Assuming default for feeder as it wasn't set in setup().

        // Reset encoders if needed, or run without encoders
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feeder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void intake() {
        intake.setPower(1.0);
    }

    public void outtake() {
        intake.setPower(-1.0);
    }

    public void stopIntake() {
        intake.setPower(0);
    }

    public void feedShooter() {
        feeder.setPower(0.65); // Value from MaviUzak drive_forward_with_feeder
    }

    public void unfeedShooter() {
        feeder.setPower(-0.65);
        intake.setPower(-0.65);
    }

    public void stopFeeder() {
        feeder.setPower(0);
    }

    public void stopAll() {
        stopIntake();
        stopFeeder();
    }
}
