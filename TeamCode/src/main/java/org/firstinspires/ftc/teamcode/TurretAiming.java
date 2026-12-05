package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Turret Aiming", group = "Testing")
public class TurretAiming extends LinearOpMode {
    private static final String TURRET_SERVO_NAME = "nectarturret";
    private static final String TURRET_ENCODER_NAME = "nectarturretencoder";

    // Pedro field coordinates in inches. Verify these against the HIVE center.
    private static final double HIVE_X_IN = 57.8;
    private static final double HIVE_Y_IN = 84.0;

    // The robot must physically be at this pose when Start is pressed.
    private static final double START_X_IN = 86.3;
    private static final double START_Y_IN = 132.6;
    private static final double START_HEADING_RAD = Math.toRadians(270.0);

    // Turret pivot position relative to the Pedro robot origin.
    private static final double TURRET_FORWARD_OFFSET_IN = -3.21374;
    private static final double TURRET_LEFT_OFFSET_IN = 0.0;

    // AXON analog output calibration. Replace these with measured minimum and
    // maximum voltages across one complete AXON output-shaft revolution.
    private static final double ENCODER_MIN_VOLTAGE = 0.0;
    private static final double ENCODER_MAX_VOLTAGE = 3.244;
    private static final double ENCODER_VALID_MARGIN_VOLTAGE = 0.05;

    // goBILDA Gear-Driven Turret reduction: 2.75 servo turns per turret turn.
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.75;

    // Provisional directions. Positive turret angle is counterclockwise when
    // viewed from above. Verify each sign once on the assembled robot.
    private static final double TURRET_ENCODER_SIGN = 1.0;
    private static final double TURRET_POWER_SIGN = 1.0;

    // Conservative starting gains. Tune these on the robot.
    private static final double TURRET_KP = 0.60;
    private static final double TURRET_KD = 0.00;
    private static final double TURRET_KS = 0.04;
    private static final double MAX_AUTO_AIM_POWER = 1; //0.15
    private static final double MANUAL_POWER = 0.20;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(2.0);

    // Protect turret wiring. Adjust these to the measured physical limits.
    private static final double MIN_TURRET_ANGLE_RAD = Math.toRadians(-60);
    private static final double MAX_TURRET_ANGLE_RAD = Math.toRadians(150.0);

    @Override
    public void runOpMode() {
        CRServo turret = hardwareMap.get(CRServo.class, TURRET_SERVO_NAME);
        AnalogInput turretEncoder = hardwareMap.get(
                AnalogInput.class,
                TURRET_ENCODER_NAME
        );
        PinpointLocalizer localizer = new PinpointLocalizer(
                hardwareMap,
                Constants.localizerConfig
        );

        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));

        double encoderVoltage = turretEncoder.getVoltage();
        double previousEncoderPhase = voltageToPhase(encoderVoltage);
        int servoWrapCount = 0;
        double continuousServoTurns = previousEncoderPhase;
        double zeroServoTurns = continuousServoTurns;
        // Treat the physical turret position at INIT as robot-forward (0 deg).
        // The turret must be facing forward when INIT is pressed. A can still
        // be pressed before Start to re-zero after manual alignment.
        boolean turretZeroed = true;
        boolean previousA = false;

        // The INIT position is zero automatically. Use the left stick to align
        // the turret and press A if the starting position needs correction.
        while (!isStarted() && !isStopRequested()) {
            localizer.update();

            encoderVoltage = turretEncoder.getVoltage();
            boolean encoderValid = isEncoderVoltageValid(encoderVoltage);
            double encoderPhase = voltageToPhase(encoderVoltage);

            if (encoderValid) {
                double phaseChange = encoderPhase - previousEncoderPhase;
                if (phaseChange < -0.5) {
                    servoWrapCount++;
                } else if (phaseChange > 0.5) {
                    servoWrapCount--;
                }
                continuousServoTurns = servoWrapCount + encoderPhase;
                previousEncoderPhase = encoderPhase;
            }

            boolean aPressed = gamepad1.a;
            boolean zeroRequested = aPressed && !previousA && encoderValid;
            if (zeroRequested) {
                zeroServoTurns = continuousServoTurns;
                turretZeroed = true;
            }
            previousA = aPressed;

            double currentTurretAngle = servoTurnsToTurretRadians(
                    continuousServoTurns - zeroServoTurns
            );
            double manualCommand = Range.clip(gamepad1.left_stick_x, -1.0, 1.0)
                    * MANUAL_POWER;

            if (!encoderValid || zeroRequested) {
                manualCommand = 0.0;
            } else if (turretZeroed) {
                manualCommand = applySoftwareLimits(
                        manualCommand,
                        currentTurretAngle
                );
            }

            turret.setPower(TURRET_POWER_SIGN * manualCommand);

            telemetry.addLine("INIT position is turret zero (robot-forward)");
            telemetry.addLine("After manual alignment, press G1 A to re-zero");
            telemetry.addLine("G1 left stick X: slow manual movement");
            telemetry.addData("Encoder valid", encoderValid);
            telemetry.addData("Encoder voltage", "%.4f V", encoderVoltage);
            telemetry.addData("Encoder phase", "%.4f turns", encoderPhase);
            telemetry.addData("Servo wrap count", servoWrapCount);
            telemetry.addData("Turret zeroed", turretZeroed);
            telemetry.addData("Turret angle", "%.1f deg",
                    Math.toDegrees(currentTurretAngle));
            telemetry.update();
            idle();
        }

        turret.setPower(0.0);
        if (isStopRequested()) {
            return;
        }

        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));

        ElapsedTime loopTimer = new ElapsedTime();
        double previousTurretAngle = servoTurnsToTurretRadians(
                continuousServoTurns - zeroServoTurns
        );

        try {
            while (opModeIsActive()) {
                localizer.update();
                Pose robotPose = localizer.pose();

                encoderVoltage = turretEncoder.getVoltage();
                boolean encoderValid = isEncoderVoltageValid(encoderVoltage);
                double encoderPhase = voltageToPhase(encoderVoltage);

                if (encoderValid) {
                    double phaseChange = encoderPhase - previousEncoderPhase;
                    if (phaseChange < -0.5) {
                        servoWrapCount++;
                    } else if (phaseChange > 0.5) {
                        servoWrapCount--;
                    }
                    continuousServoTurns = servoWrapCount + encoderPhase;
                    previousEncoderPhase = encoderPhase;
                }

                double currentTurretAngle = servoTurnsToTurretRadians(
                        continuousServoTurns - zeroServoTurns
                );
                double deltaTime = Math.max(loopTimer.seconds(), 0.001);
                loopTimer.reset();
                double turretVelocity = (currentTurretAngle - previousTurretAngle)
                        / deltaTime;
                previousTurretAngle = currentTurretAngle;

                double heading = robotPose.heading();
                boolean poseValid = Double.isFinite(robotPose.x())
                        && Double.isFinite(robotPose.y())
                        && Double.isFinite(heading);

                double headingCos = Math.cos(heading);
                double headingSin = Math.sin(heading);
                double turretX = robotPose.x()
                        + TURRET_FORWARD_OFFSET_IN * headingCos
                        - TURRET_LEFT_OFFSET_IN * headingSin;
                double turretY = robotPose.y()
                        + TURRET_FORWARD_OFFSET_IN * headingSin
                        + TURRET_LEFT_OFFSET_IN * headingCos;

                double targetFieldBearing = Math.atan2(
                        HIVE_Y_IN - turretY,
                        HIVE_X_IN - turretX
                );
                double requestedTurretAngle = wrapRadians(targetFieldBearing - heading);
                boolean targetWithinLimits = requestedTurretAngle >= MIN_TURRET_ANGLE_RAD
                        && requestedTurretAngle <= MAX_TURRET_ANGLE_RAD;
                double targetTurretAngle = Range.clip(
                        requestedTurretAngle,
                        MIN_TURRET_ANGLE_RAD,
                        MAX_TURRET_ANGLE_RAD
                );
                // This turret has limited travel, so use the direct positional
                // error instead of choosing a circular wrap-around shortcut.
                double turretError = targetTurretAngle - currentTurretAngle;

                boolean manualOverride = gamepad1.left_bumper;
                double turretPower = 0.0;

                if (encoderValid && turretZeroed && poseValid) {
                    if (manualOverride) {
                        turretPower = Range.clip(
                                gamepad1.left_stick_x,
                                -1.0,
                                1.0
                        ) * MANUAL_POWER;
                    } else if (Math.abs(turretError) > AIM_TOLERANCE_RAD) {
                        turretPower = TURRET_KP * turretError
                                - TURRET_KD * turretVelocity
                                + Math.copySign(TURRET_KS, turretError);
                        turretPower = Range.clip(
                                turretPower,
                                -MAX_AUTO_AIM_POWER,
                                MAX_AUTO_AIM_POWER
                        );
                    }

                    turretPower = applySoftwareLimits(
                            turretPower,
                            currentTurretAngle
                    );
                }

                turret.setPower(TURRET_POWER_SIGN * turretPower);

                boolean aimed = encoderValid
                        && turretZeroed
                        && poseValid
                        && targetWithinLimits
                        && Math.abs(turretError) <= AIM_TOLERANCE_RAD;

                telemetry.addLine("Auto-aim is always active after zeroing");
                telemetry.addLine("Hold G1 LB for manual override");
                telemetry.addData("Encoder valid", encoderValid);
                telemetry.addData("Encoder voltage", "%.4f V", encoderVoltage);
                telemetry.addData("Encoder phase", "%.4f turns", encoderPhase);
                telemetry.addData("Servo wrap count", servoWrapCount);
                telemetry.addData("Turret zeroed", turretZeroed);
                telemetry.addData("Pedro pose valid", poseValid);
                telemetry.addData("Pedro pose", "x %.1f, y %.1f, h %.1f deg",
                        robotPose.x(), robotPose.y(), Math.toDegrees(heading));
                telemetry.addData("Hive bearing", "%.1f deg",
                        Math.toDegrees(targetFieldBearing));
                telemetry.addData("Requested turret", "%.1f deg",
                        Math.toDegrees(requestedTurretAngle));
                telemetry.addData("Current turret", "%.1f deg",
                        Math.toDegrees(currentTurretAngle));
                telemetry.addData("Turret error", "%.1f deg",
                        Math.toDegrees(turretError));
                telemetry.addData("Turret power", "%.3f", turretPower);
                telemetry.addData("Target within limits", targetWithinLimits);
                telemetry.addData("Aimed", aimed);
                telemetry.update();
            }
        } finally {
            turret.setPower(0.0);
        }
    }

    private static double voltageToPhase(double voltage) {
        double voltageSpan = ENCODER_MAX_VOLTAGE - ENCODER_MIN_VOLTAGE;
        if (!Double.isFinite(voltage) || voltageSpan <= 0.0) {
            return 0.0;
        }
        return Range.clip(
                (voltage - ENCODER_MIN_VOLTAGE) / voltageSpan,
                0.0,
                1.0
        );
    }

    private static boolean isEncoderVoltageValid(double voltage) {
        return Double.isFinite(voltage)
                && voltage >= ENCODER_MIN_VOLTAGE - ENCODER_VALID_MARGIN_VOLTAGE
                && voltage <= ENCODER_MAX_VOLTAGE + ENCODER_VALID_MARGIN_VOLTAGE
                && ENCODER_MAX_VOLTAGE > ENCODER_MIN_VOLTAGE;
    }

    private static double servoTurnsToTurretRadians(double servoTurns) {
        return TURRET_ENCODER_SIGN
                * servoTurns
                * 2.0
                * Math.PI
                / SERVO_TURNS_PER_TURRET_TURN;
    }

    private static double applySoftwareLimits(double power, double turretAngle) {
        if ((turretAngle <= MIN_TURRET_ANGLE_RAD && power < 0.0)
                || (turretAngle >= MAX_TURRET_ANGLE_RAD && power > 0.0)) {
            return 0.0;
        }
        return power;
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
