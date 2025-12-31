package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

@Autonomous(name = "Professional Auto Updated", group = "Professional")
public class ProfessionalAutoUpdated extends OpMode {

    private DriveSubsystem driveSubsystem;
    private IntakeSubsystem intakeSubsystem;
    private ShooterSubsystem shooterSubsystem;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private int pathState;

    private Paths paths;

    @Override
    public void init() {
        pathTimer = new Timer();
        actionTimer = new Timer();
        opmodeTimer = new Timer();

        driveSubsystem = new DriveSubsystem(hardwareMap);
        intakeSubsystem = new IntakeSubsystem(hardwareMap);
        shooterSubsystem = new ShooterSubsystem(hardwareMap);

        // Initialize Follower Start Pose matches the start of Scoring1
        driveSubsystem.setPose(new Pose(89.350, 8.850, Math.toRadians(90)));

        paths = new Paths(driveSubsystem.getFollower());

        // Increased max power to ensure robot can overcome friction for turns/strafes
        driveSubsystem.getFollower().setMaxPower(0.8);

        telemetry.addLine("Professional Auto Updated Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    @Override
    public void loop() {
        driveSubsystem.update();
        autonomousPathUpdate();

        telemetry.addData("State", pathState);
        telemetry.addData("Path Timer", pathTimer.getElapsedTimeSeconds());

        // Debugging Pose
        Pose currentPose = driveSubsystem.getPose();
        telemetry.addData("Pose", String.format("X: %.1f, Y: %.1f, H: %.1f", currentPose.getX(), currentPose.getY(),
                Math.toDegrees(currentPose.getHeading())));

        telemetry.addData("Shooter Top", shooterSubsystem.getTopVelocity());
        telemetry.addData("Shooter Bottom", shooterSubsystem.getBottomVelocity());
        telemetry.update();
    }

    private void autonomousPathUpdate() {
        switch (pathState) {
            case 0: // Start -> Scoring1 (Go to Shoot Pos)
                driveSubsystem.followPath(paths.Scoring1, true);
                shooterSubsystem.setShooterVelocity(1400);
                setPathState(2);
                break;

           

            case 2: // Shoot Logic Preload (Wait for stability)
                if (shooterSubsystem.isStabilityReached(1400, 20, 100)) {
                    setPathState(20);
                }
                break;

            // --- SHOOTING PRELOAD (3 BALLS) ---
            case 20: // Anti-Jam / Prep

                actionTimer.resetTimer();
                setPathState(21);
                break;

            case 21: // Wait then Feed
                if (actionTimer.getElapsedTimeSeconds() > 0.3) {
                    intakeSubsystem.feedShooter();
                    intakeSubsystem.intake(); // Assist feed
                    actionTimer.resetTimer();
                    setPathState(3); // Feeding Ball 1
                }
                break;

            case 3: // Feed Duration Ball 1
                if (actionTimer.getElapsedTimeSeconds() > 0.5) {
                    intakeSubsystem.unfeedShooter();
                    setPathState(31);
                }
                break;

            case 31: // Wait for Stability Ball 2
                if (shooterSubsystem.isStabilityReached(1400, 20, 100) && pathTimer.getElapsedTimeSeconds() > 0.3) {
                    intakeSubsystem.feedShooter();
                    actionTimer.resetTimer();
                    setPathState(32); // Feeding Ball 2
                }
                break;

            case 32: // Feed Duration Ball 2
                if (actionTimer.getElapsedTimeSeconds() > 0.3) {
                    intakeSubsystem.unfeedShooter();
                    setPathState(33);
                }
                break;

            case 33: // Wait for Stability Ball 3
                if (shooterSubsystem.isStabilityReached(1400, 20, 100) && pathTimer.getElapsedTimeSeconds() > 0.3) {
                    intakeSubsystem.feedShooter();
                    actionTimer.resetTimer();
                    setPathState(34); // Feeding Ball 3
                }
                break;

            case 34: // Feed Duration Ball 3 & Finish
                if (actionTimer.getElapsedTimeSeconds() > 0.5) {
                    intakeSubsystem.stopFeeder();
                    intakeSubsystem.stopIntake();
                    shooterSubsystem.stop(); // Stop shooter to save power/noise moving to intake

                    driveSubsystem.followPath(paths.FirstGrouptoTake, true);
                    setPathState(4);
                }
                break;

            case 4: // FirstGrouptoTake -> Intake1 Preparation
                if (!driveSubsystem.isBusy()) {
                    intakeSubsystem.intake(); // Start Intake
                    intakeSubsystem.feedShooter(); // Keep feeder running to pull ball in?
                    // Previous code ran feeder during intake.
                    driveSubsystem.followPath(paths.Intake1, true);
                    setPathState(5);
                }
                break;

            case 5: // Intaking (Intake1 Path)
                if (!driveSubsystem.isBusy()) {
                    // Path finished, we should have the ball.
                    // Stop intake or keep it running for a moment?
                    // Usually good to keep running while moving back for a sec or stop now.
                    // Let's stop after a brief delay or immediately if we trust the path.
                    // The path is short (100->135).

                    // Prepare to return
                    driveSubsystem.followPath(paths.Scoring2, true);
                    setPathState(6);
                }
                break;

            case 6: // Moving Scoring2 (Return to Shoot Pos)
                if (actionTimer.getElapsedTimeSeconds() > 0.9) {
                    intakeSubsystem.stopFeeder();
                }
                if (!driveSubsystem.isBusy()) {
                    intakeSubsystem.stopIntake();
                    intakeSubsystem.stopFeeder();
                    shooterSubsystem.setShooterVelocity(1250); // Spin up again
                    setPathState(7);
                }
                break;

            case 7: // Shoot Logic Sample 1 (Wait for stability)
                if (shooterSubsystem.isStabilityReached(1250, 50, 200)) {
                    setPathState(70);
                }
                break;

            // --- SHOOTING SAMPLE 1 (1 BALL) ---
            case 70: // Anti-Jam
                intakeSubsystem.unfeedShooter();
                actionTimer.resetTimer();
                setPathState(71);
                break;

            case 71: // Prep Feed
                if (actionTimer.getElapsedTimeSeconds() > 0.2) {
                    intakeSubsystem.feedShooter();
                    intakeSubsystem.intake();
                    actionTimer.resetTimer();
                    setPathState(8);
                }
                break;

            case 8: // Feed Duration Ball 1
                if (actionTimer.getElapsedTimeSeconds() > 0.5) {
                    intakeSubsystem.stopFeeder();
                    intakeSubsystem.stopIntake();
                    shooterSubsystem.stop();
                    setPathState(-1); // End
                }
                break;
        }
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    public static class Paths {

        public PathChain Scoring1;
        public PathChain FirstGrouptoTake;
        public PathChain Intake1;
        public PathChain Scoring2;

        public Paths(Follower follower) {
            Scoring1 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(89.350, 8.850), new Pose(86.000, 20.000)))
                    .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(65))
                    .build();

            FirstGrouptoTake = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(86.000, 20.000), new Pose(100.000, 36.000)))
                    .setLinearHeadingInterpolation(Math.toRadians(65), Math.toRadians(0))
                    .build();

            Intake1 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(100.000, 36.000), new Pose(135.000, 36.000)))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            Scoring2 = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(new Pose(135.000, 36.000), new Pose(86.000, 20.000)))
                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(65))
                    .build();
        }
    }
}
