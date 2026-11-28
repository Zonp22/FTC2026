package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Turret Aiming", group = "Testing")
public class TurretAiming extends LinearOpMode {
    private static final String TURRET_SERVO_NAME = "pollenturret";
    private static final String TURRET_ENCODER_NAME = "turretencoder";

    // Pedro field coordinates in inches. Verify these against the actual CELL center.
    private static final double TARGET_X_IN = 57.8;
    private static final double TARGET_Y_IN = 84.0;

    private static final double START_X_IN = 86.3;
    private static final double START_Y_IN = 132.6;
    private static final double START_HEADING_RAD = Math.toRadians(270.0);

    // Turret pivot position relative to the Pedro robot origin.
    private static final double TURRET_FORWARD_OFFSET_IN = -3.21374;
    private static final double TURRET_LEFT_OFFSET_IN = 0.0;

    // Change this to the encoder counts measured during one full turret-output turn.
    //The number of encoder ticks recorded when the turret rotates exactly one complete 360° revolution.
    private static final double TURRET_TICKS_PER_OUTPUT_REV = 8192.0; 
    private static final double TURRET_ENCODER_SIGN = 1.0;
    private static final double TURRET_POWER_SIGN = 1.0;

    private static final double TURRET_KP = 0.70;
    private static final double TURRET_KD = 0.03;
    private static final double TURRET_KS = 0.05;
    private static final double MAX_AUTO_AIM_POWER = 0.50;
    private static final double MANUAL_POWER = 0.20;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(1.0);

    // Protect turret wiring. Adjust these limits to match the physical mechanism.
    private static final double MIN_TURRET_ANGLE_RAD = Math.toRadians(-150.0);
    private static final double MAX_TURRET_ANGLE_RAD = Math.toRadians(150.0);

    @Override
    public void runOpMode() {
        CRServo turret = hardwareMap.get(CRServo.class, TURRET_SERVO_NAME);
        DcMotorEx turretEncoder = hardwareMap.get(DcMotorEx.class, TURRET_ENCODER_NAME);
        PinpointLocalizer localizer = new PinpointLocalizer(
                hardwareMap,
                Constants.localizerConfig
        );

        turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));

        boolean turretZeroed = false;
        boolean previousA = false;

        // Before starting, point the turret straight forward and press A. The left
        // stick can be used to move it slowly into the forward-zero position.
        while (!isStarted() && !isStopRequested()) {
            localizer.update();

            double manualCommand = Range.clip(gamepad1.left_stick_x, -1.0, 1.0)
                    * MANUAL_POWER;
            turret.setPower(TURRET_POWER_SIGN * manualCommand);

            boolean aPressed = gamepad1.a;
            if (aPressed && !previousA) {
                turret.setPower(0.0);
                turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                turretZeroed = true;
            }
            previousA = aPressed;

            telemetry.addLine("Point turret straight forward, then press G1 A to zero");
            telemetry.addLine("G1 left stick X: slow manual turret movement");
            telemetry.addData("Turret zeroed", turretZeroed);
            telemetry.addData("Encoder ticks", turretEncoder.getCurrentPosition());
            telemetry.update();
            idle();
        }

        turret.setPower(0.0);
        if (isStopRequested()) {
            return;
        }

        // The robot must physically be at this pose when Start is pressed.
        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));

        try {
            while (opModeIsActive()) {
                localizer.update();
                Pose robotPose = localizer.pose();

                double heading = robotPose.heading();
                double headingCos = Math.cos(heading);
                double headingSin = Math.sin(heading);

                double turretX = robotPose.x()
                        + TURRET_FORWARD_OFFSET_IN * headingCos
                        - TURRET_LEFT_OFFSET_IN * headingSin;
                double turretY = robotPose.y()
                        + TURRET_FORWARD_OFFSET_IN * headingSin
                        + TURRET_LEFT_OFFSET_IN * headingCos;

                double targetFieldBearing = Math.atan2(
                        TARGET_Y_IN - turretY,
                        TARGET_X_IN - turretX
                );
                double requestedTurretAngle = wrapRadians(targetFieldBearing - heading);
                boolean targetWithinLimits = requestedTurretAngle >= MIN_TURRET_ANGLE_RAD
                        && requestedTurretAngle <= MAX_TURRET_ANGLE_RAD;
                double targetTurretAngle = Range.clip(
                        requestedTurretAngle,
                        MIN_TURRET_ANGLE_RAD,
                        MAX_TURRET_ANGLE_RAD
                );

                double currentTurretAngle = ticksToRadians(
                        turretEncoder.getCurrentPosition()
                );
                double turretVelocity = ticksToRadians(turretEncoder.getVelocity());
                double turretError = wrapRadians(targetTurretAngle - currentTurretAngle);

                boolean autoAimRequested = gamepad1.right_bumper;
                double turretPower;
                if (autoAimRequested && turretZeroed) {
                    if (Math.abs(turretError) <= AIM_TOLERANCE_RAD) {
                        turretPower = 0.0;
                    } else {
                        turretPower = TURRET_KP * turretError
                                - TURRET_KD * turretVelocity
                                + Math.copySign(TURRET_KS, turretError);
                        turretPower = Range.clip(
                                turretPower,
                                -MAX_AUTO_AIM_POWER,
                                MAX_AUTO_AIM_POWER
                        );
                    }
                } else {
                    turretPower = Range.clip(gamepad1.left_stick_x, -1.0, 1.0)
                            * MANUAL_POWER;
                }

                // Do not drive farther into either software limit.
                if ((currentTurretAngle <= MIN_TURRET_ANGLE_RAD && turretPower < 0.0)
                        || (currentTurretAngle >= MAX_TURRET_ANGLE_RAD && turretPower > 0.0)) {
                    turretPower = 0.0;
                }

                turret.setPower(TURRET_POWER_SIGN * turretPower);

                telemetry.addLine("Hold G1 right bumper to auto-aim");
                telemetry.addData("Turret zeroed", turretZeroed);
                telemetry.addData("Pedro pose", "x %.1f, y %.1f, h %.1f deg",
                        robotPose.x(), robotPose.y(), Math.toDegrees(heading));
                telemetry.addData("Target bearing", "%.1f deg",
                        Math.toDegrees(targetFieldBearing));
                telemetry.addData("Requested turret", "%.1f deg",
                        Math.toDegrees(requestedTurretAngle));
                telemetry.addData("Current turret", "%.1f deg",
                        Math.toDegrees(currentTurretAngle));
                telemetry.addData("Turret error", "%.1f deg",
                        Math.toDegrees(turretError));
                telemetry.addData("Turret power", "%.3f", turretPower);
                telemetry.addData("Target within limits", targetWithinLimits);
                telemetry.update();
            }
        } finally {
            turret.setPower(0.0);
        }
    }

    private static double ticksToRadians(double ticks) {
        return TURRET_ENCODER_SIGN
                * ticks
                * 2.0
                * Math.PI
                / TURRET_TICKS_PER_OUTPUT_REV;
    }

    private static double wrapRadians(double angle) {
        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }
        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }
        return angle;
    }
}
