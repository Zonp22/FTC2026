package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "PIDF Tuner", group = "Tuning")
public class PIDFTuner extends LinearOpMode {

    private static final double MAX_TPS = 2800;
    private static final double DEFAULT_TARGET_TPS = 1820;
    private static final double READY_TOLERANCE_TPS = 50 * 28.0 / 60.0;

    private DcMotorEx shooter;
    private PIDFCoefficients originalPidf;

    private double p;
    private double i;
    private double d;
    private double f;
    private double targetTps = DEFAULT_TARGET_TPS;

    private int selectedParameter = 0;
    private boolean shooterRunning = false;

    private boolean lastA;
    private boolean lastX;
    private boolean lastY;
    private boolean lastDpadUp;
    private boolean lastDpadDown;
    private boolean lastDpadLeft;
    private boolean lastDpadRight;

    @Override
    public void runOpMode() throws InterruptedException {
        shooter = hardwareMap.get(DcMotorEx.class, "pollenshooter");
        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        originalPidf = shooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        p = originalPidf.p;
        i = originalPidf.i;
        d = originalPidf.d;
        f = originalPidf.f;

        telemetry.addLine("PIDF Tuner ready");
        telemetry.addLine("Secure and guard the flywheel before starting");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                handleControls();

                if (shooterRunning) {
                    shooter.setVelocity(targetTps);
                } else {
                    shooter.setVelocity(0);
                }

                double actualTps = shooter.getVelocity();
                double errorTps = targetTps - actualTps;

                telemetry.addLine("A: run/stop   X: restore original PIDF");
                telemetry.addLine("Y: zero P/I/D and keep F");
                telemetry.addLine("D-pad up/down: select parameter");
                telemetry.addLine("D-pad left/right: decrease/increase");
                telemetry.addLine("Hold LB: fine step   Hold RB: coarse step");
                telemetry.addData("Shooter", shooterRunning ? "RUNNING" : "STOPPED");
                telemetry.addData("Selected", selectedParameterName());
                telemetry.addData("Adjustment step", "%.4f", selectedStep());
                telemetry.addData("P", "%.6f", p);
                telemetry.addData("I", "%.6f", i);
                telemetry.addData("D", "%.6f", d);
                telemetry.addData("F", "%.6f", f);
                telemetry.addData("Target", "%.1f TPS / %.0f RPM", targetTps, tpsToRpm(targetTps));
                telemetry.addData("Actual", "%.1f TPS / %.0f RPM", actualTps, tpsToRpm(actualTps));
                telemetry.addData("Error", "%.1f TPS / %.0f RPM", errorTps, tpsToRpm(errorTps));
                telemetry.addData("Ready (within 50 RPM)", shooterRunning && Math.abs(errorTps) <= READY_TOLERANCE_TPS);
                telemetry.addData("Copy to code", "setPollenShooterPIDF(%.6f, %.6f, %.6f, %.6f);", p, i, d, f);
                telemetry.update();

                idle();
            }
        } finally {
            shooter.setVelocity(0);
            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, originalPidf);
        }
    }

    private void handleControls() {
        boolean coefficientsChanged = false;

        if (gamepad1.a && !lastA) {
            shooterRunning = !shooterRunning;
        }

        if (gamepad1.x && !lastX) {
            p = originalPidf.p;
            i = originalPidf.i;
            d = originalPidf.d;
            f = originalPidf.f;
            targetTps = DEFAULT_TARGET_TPS;
            coefficientsChanged = true;
        }

        if (gamepad1.y && !lastY) {
            p = 0;
            i = 0;
            d = 0;
            coefficientsChanged = true;
        }

        if (gamepad1.dpad_up && !lastDpadUp) {
            selectedParameter = (selectedParameter + 4) % 5;
        }

        if (gamepad1.dpad_down && !lastDpadDown) {
            selectedParameter = (selectedParameter + 1) % 5;
        }

        if (gamepad1.dpad_right && !lastDpadRight) {
            adjustSelectedParameter(selectedStep());
            coefficientsChanged = selectedParameter < 4;
        }

        if (gamepad1.dpad_left && !lastDpadLeft) {
            adjustSelectedParameter(-selectedStep());
            coefficientsChanged = selectedParameter < 4;
        }

        if (coefficientsChanged) {
            shooter.setVelocityPIDFCoefficients(p, i, d, f);
        }

        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
    }

    private void adjustSelectedParameter(double amount) {
        switch (selectedParameter) {
            case 0:
                p = Math.max(0, p + amount);
                break;
            case 1:
                i = Math.max(0, i + amount);
                break;
            case 2:
                d = Math.max(0, d + amount);
                break;
            case 3:
                f = Math.max(0, f + amount);
                break;
            case 4:
                targetTps = Math.max(0, Math.min(MAX_TPS, targetTps + amount));
                break;
            default:
                break;
        }
    }

    private String selectedParameterName() {
        switch (selectedParameter) {
            case 0:
                return "P";
            case 1:
                return "I";
            case 2:
                return "D";
            case 3:
                return "F";
            case 4:
                return "Target TPS";
            default:
                return "Unknown";
        }
    }

    private double selectedStep() {
        double step;

        switch (selectedParameter) {
            case 1:
                step = 0.01;
                break;
            case 4:
                step = 50;
                break;
            default:
                step = 0.1;
                break;
        }

        if (gamepad1.right_bumper) {
            step *= 10;
        } else if (gamepad1.left_bumper) {
            step *= 0.1;
        }

        return step;
    }

    private static double tpsToRpm(double tps) {
        return tps * 60.0 / 28.0;
    }
}
