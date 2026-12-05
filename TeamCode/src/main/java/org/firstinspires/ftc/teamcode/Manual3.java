package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Manual3", group = "Main")
public class Manual3 extends LinearOpMode {
    private static final double POLLEN_KS = 0.1;
    private static final double POLLEN_KV = 0.00064;
    private static final double POLLEN_KP = 0.012;
    private static final double POLLEN_ANGLE_STEP = 0.01;
    private static final double CLOSE_SHOT_Y_THRESHOLD_IN = 16.5;
    private static final double CLOSE_SHOT_ANGLE_POSITION = 0.05;

    private static final String TURRET_ENCODER_NAME = "pollenturretencoder";

    // Blue-side setup targets the two CELLs on the red/right-side HIVE.
    // These are the saved nominal field coordinates for each CELL center.
    private static final double HIVE_X_IN = 84.75;
    private static final double AUDIENCE_CELL_Y_IN = 53.42;
    private static final double BACK_CELL_Y_IN = 90.58;

    // Pedro pose is measured at the robot's rotational center.
    private static final double START_X_IN = 8.2638;
    private static final double START_Y_IN = 7.95276;
    private static final double START_HEADING_RAD = 0.0;

    private static final double TURRET_FORWARD_OFFSET_IN = -3.21374;
    private static final double TURRET_LEFT_OFFSET_IN = 0.0;

    private static final double ENCODER_MIN_VOLTAGE = 0.0;
    private static final double ENCODER_MAX_VOLTAGE = 3.244;
    private static final double ENCODER_VALID_MARGIN_VOLTAGE = 0.05;
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.75;

    private static final double TURRET_ENCODER_SIGN = 1.0;
    private static final double TURRET_POWER_SIGN = 1.0;

    private static final double TURRET_KP = 0.60;
    private static final double TURRET_KD = 0.00;
    private static final double TURRET_KS = 0.04;
    private static final double MAX_AUTO_AIM_POWER = 1.0;
    private static final double TURRET_MANUAL_POWER = 0.20;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(2.0);

    private static final double MIN_TURRET_ANGLE_RAD = Math.toRadians(-60.0);
    private static final double MAX_TURRET_ANGLE_RAD = Math.toRadians(150.0);

    private System robot;
    private boolean isCounting = false;
    private boolean isFlowerUp = true;
    private boolean currentA = true;
    private boolean lastA = true;

    private boolean isPollenGateClosed = false;
    private boolean currentB = true;
    private boolean lastB = true;
    private boolean lastRT = true;
    private boolean currentRT = true;
    private boolean lastLT = true;
    private boolean currentLT = true;
    private boolean isShooting = false;
    private boolean previousAngleUp = false;
    private boolean previousAngleDown = false;

    private double shooterVelocity = System.pollenRpmToTps(1400);
    private double collectionPower = 1;
    private double pollenAnglePosition = 0.0;
    private double manualPower = 0.0;
    private double voltage;

    @Override
    public void runOpMode() {
        robot = new System();
        robot.motorSetup(hardwareMap, robot.motorConfigs);
        robot.servoSetup(hardwareMap, robot.servoConfigs);
        robot.setDirection(robot.motorReverses);
        robot.setEncoder(robot.motorEncodes);

        robot.pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.imuSetup(
                hardwareMap,
                robot.imuConfig,
                RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        );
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
        TurretEncoderTracker turretTracker = new TurretEncoderTracker(encoderVoltage);
        boolean turretZeroed = isEncoderVoltageValid(encoderVoltage);
        boolean previousInitZeroButton = false;
        robot.pollenTurret.setPower(0.0);

        // INIT keeps turret power at zero and continuously treats the current
        // hand-positioned location as 0 degrees. G1 A is an INIT-only backup zero.
        while (!isStarted() && !isStopRequested()) {
            encoderVoltage = turretEncoder.getVoltage();
            boolean encoderValid = isEncoderVoltageValid(encoderVoltage);
            if (encoderValid) {
                turretTracker.update(encoderVoltage);
                turretTracker.zero();
                turretZeroed = true;
            }

            boolean initZeroButton = gamepad1.a;
            if (encoderValid && initZeroButton && !previousInitZeroButton) {
                turretTracker.zero();
                turretZeroed = true;
            }
            previousInitZeroButton = initZeroButton;

            telemetry.addData("Turret angle", "%.1f deg",
                    Math.toDegrees(turretTracker.getTurretAngle()));
            telemetry.update();
            idle();
        }

        robot.pollenTurret.setPower(0.0);
        if (isStopRequested()) {
            return;
        }

        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));
        robot.setFlower(1);
        robot.setPollenGate(0.5);
        robot.setPollenAngle(pollenAnglePosition);
        robot.imuResetYaw();
        isFlowerUp = robot.flowerR.getPosition() > 0.75;

        ElapsedTime intakeTimer = new ElapsedTime();
        ElapsedTime turretLoopTimer = new ElapsedTime();
        double previousTurretAngle = turretTracker.getTurretAngle();
        boolean targetBackCell = false;
        boolean previousTargetButton = false;

        try {
            while (opModeIsActive()) {
                voltage = robot.getBatteryVoltage(hardwareMap);
                localizer.update();
                Pose robotPose = localizer.pose();

                encoderVoltage = turretEncoder.getVoltage();
                boolean encoderValid = isEncoderVoltageValid(encoderVoltage);
                if (encoderValid) {
                    turretTracker.update(encoderVoltage);
                }

                double currentTurretAngle = turretTracker.getTurretAngle();
                double deltaTime = Math.max(turretLoopTimer.seconds(), 0.001);
                turretLoopTimer.reset();
                double turretVelocity = (currentTurretAngle - previousTurretAngle)
                        / deltaTime;
                previousTurretAngle = currentTurretAngle;

                double poseHeading = robotPose.heading();
                boolean poseValid = Double.isFinite(robotPose.x())
                        && Double.isFinite(robotPose.y())
                        && Double.isFinite(poseHeading);

                double headingCos = Math.cos(poseHeading);
                double headingSin = Math.sin(poseHeading);
                double turretX = robotPose.x()
                        + TURRET_FORWARD_OFFSET_IN * headingCos
                        - TURRET_LEFT_OFFSET_IN * headingSin;
                double turretY = robotPose.y()
                        + TURRET_FORWARD_OFFSET_IN * headingSin
                        + TURRET_LEFT_OFFSET_IN * headingCos;

                boolean targetButton = gamepad2.y;
                if (targetButton && !previousTargetButton) {
                    targetBackCell = !targetBackCell;
                }
                previousTargetButton = targetButton;
                double targetY = targetBackCell
                        ? BACK_CELL_Y_IN
                        : AUDIENCE_CELL_Y_IN;

                double targetFieldBearing = Math.atan2(
                        targetY - turretY,
                        HIVE_X_IN - turretX
                );
                double requestedTurretAngle = wrapRadians(
                        targetFieldBearing - poseHeading
                );
                boolean targetWithinLimits = requestedTurretAngle >= MIN_TURRET_ANGLE_RAD
                        && requestedTurretAngle <= MAX_TURRET_ANGLE_RAD;
                double targetTurretAngle = Range.clip(
                        requestedTurretAngle,
                        MIN_TURRET_ANGLE_RAD,
                        MAX_TURRET_ANGLE_RAD
                );
                double turretError = targetTurretAngle - currentTurretAngle;

                // G2 left stick X is unused by the original Manual controls.
                boolean turretManualOverride = Math.abs(gamepad2.left_stick_x) > 0.05;
                double turretPower = 0.0;

                if (encoderValid && turretZeroed && poseValid) {
                    if (turretManualOverride) {
                        turretPower = Range.clip(
                                gamepad2.left_stick_x,
                                -1.0,
                                1.0
                        ) * TURRET_MANUAL_POWER;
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
                    turretPower = applyTurretLimits(
                            turretPower,
                            currentTurretAngle
                    );
                }

                robot.pollenTurret.setPower(TURRET_POWER_SIGN * turretPower);

                if (gamepad1.left_bumper) {
                    robot.imuResetYaw();
                }

                double driveHeading = robot.getHeading();
                double y = -gamepad1.left_stick_y;
                double x = gamepad1.left_stick_x;
                double rx = gamepad1.right_stick_x * 0.8;

                if (Math.abs(y) > 0.01
                        || Math.abs(x) > 0.01
                        || Math.abs(rx) > 0.01) {
                    double rotX = x * Math.cos(-driveHeading)
                            - y * Math.sin(-driveHeading);
                    double rotY = x * Math.sin(-driveHeading)
                            + y * Math.cos(-driveHeading);
                    double denominator = Math.max(
                            Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx),
                            1.0
                    );

                    robot.drive(
                            (rotY + rotX + rx) / denominator,
                            (rotY - rotX - rx) / denominator,
                            (rotY - rotX + rx) / denominator,
                            (rotY + rotX - rx) / denominator
                    );
                } else {
                    robot.stopDrive();
                }

                // 0.0 is the steepest launch angle; 1.0 is the shallowest.
                boolean angleUp = gamepad2.dpad_up;
                boolean angleDown = gamepad2.dpad_down;
                if (angleUp && !previousAngleUp) {
                    pollenAnglePosition += POLLEN_ANGLE_STEP;
                } else if (angleDown && !previousAngleDown) {
                    pollenAnglePosition -= POLLEN_ANGLE_STEP;
                }
                previousAngleUp = angleUp;
                previousAngleDown = angleDown;
                pollenAnglePosition = Range.clip(pollenAnglePosition, 0.0, 1.0);
                boolean closeShotAngleOverride = robotPose.y()
                        < CLOSE_SHOT_Y_THRESHOLD_IN;
                double commandedPollenAngle = closeShotAngleOverride
                        ? CLOSE_SHOT_ANGLE_POSITION
                        : pollenAnglePosition;
                robot.setPollenAngle(commandedPollenAngle);

                boolean collecting = gamepad2.left_bumper;

                if (gamepad2.x && !isCounting) {
                    intakeTimer.reset();
                    isCounting = true;
                }
                if (isCounting && !gamepad2.x && intakeTimer.seconds() > 0.1) {
                    isCounting = false;
                }

                if (gamepad2.dpadRightWasPressed()) {
                    collectionPower += collectionPower >= 1.0 ? 0.0 : 0.05;
                } else if (gamepad2.dpadLeftWasPressed()) {
                    collectionPower -= collectionPower <= 0.0 ? 0.0 : 0.05;
                }
                collectionPower = Range.clip(collectionPower, 0.0, 1.0);

                double intakePower = isCounting
                        ? -0.5
                        : (collecting ? collectionPower : 0.0);
                double transferPower = isCounting
                        ? -0.5
                        : (collecting ? 1.0 : 0.0);
                robot.intake(intakePower);
                robot.transfer(transferPower);

                currentA = gamepad2.a;
                if (currentA != lastA) {
                    lastA = currentA;
                    if (!currentA) {
                        robot.setFlower(isFlowerUp ? 0.5 : 1.0);
                        isFlowerUp = !isFlowerUp;
                    }
                }

                currentB = gamepad2.b;
                if (currentB != lastB) {
                    lastB = currentB;
                    if (!currentB) {
                        robot.setPollenGate(isPollenGateClosed ? 0.45 : 1.0);
                        isPollenGateClosed = !isPollenGateClosed;
                    }
                }

                currentRT = gamepad2.right_trigger_pressed;
                if (currentRT != lastRT) {
                    lastRT = currentRT;
                    if (!currentRT) {
                        shooterVelocity = Math.min(
                                System.pollenRpmToTps(6000),
                                shooterVelocity + System.pollenRpmToTps(25)
                        );
                    }
                }

                currentLT = gamepad2.left_trigger_pressed;
                if (currentLT != lastLT) {
                    lastLT = currentLT;
                    if (!currentLT) {
                        shooterVelocity = Math.max(
                                0.0,
                                shooterVelocity - System.pollenRpmToTps(25)
                        );
                    }
                }

                if (gamepad2.rightBumperWasPressed()) {
                    isShooting = !isShooting;
                }

                double actualShooterTps = robot.pollenShooter.getVelocity();
                double shooterErrorTps = shooterVelocity - actualShooterTps;
                double shooterFeedforward = 0.0;
                double shooterFeedback = 0.0;
                double shooterPower = 0.0;
                double voltageCompensation = 1.0;

                if (isShooting) {
                    if (shooterVelocity == 0.0) {
                        shooterPower = manualPower;
                    } else {
                        shooterFeedforward = POLLEN_KS * Math.signum(shooterVelocity)
                                + POLLEN_KV * shooterVelocity;
                        shooterFeedback = POLLEN_KP
                                * (shooterVelocity - actualShooterTps);
                        shooterPower = shooterFeedforward + shooterFeedback;

                        if (voltage > 0.0 && Double.isFinite(voltage)) {
                            voltageCompensation = 12.0 / voltage;
                            shooterPower *= voltageCompensation;
                        }
                    }

                    shooterPower = Range.clip(shooterPower, 0.0, 1.0);
                    robot.pollenShooter.setPower(shooterPower);
                } else {
                    robot.pollenShooter.setPower(0.0);
                }

                boolean aimed = encoderValid
                        && turretZeroed
                        && poseValid
                        && targetWithinLimits
                        && Math.abs(turretError) <= AIM_TOLERANCE_RAD;

                telemetry.addData(
                        "Pollen Gate",
                        robot.pollenGate.getPosition() >= 0.75 ? "Close" : "Open"
                );
                telemetry.addData("Pollen Angle", "command %.3f, servo %.3f",
                        commandedPollenAngle, robot.pollenAngle.getPosition());
                telemetry.addData("Pollen Angle Manual", "%.3f (0 steep, 1 shallow)",
                        pollenAnglePosition);
                telemetry.addData("Robot-center Y", "%.1f in%s",
                        robotPose.y(),
                        closeShotAngleOverride ? " (angle forced to 0.05)" : "");
                telemetry.addData("Transfer Power", collectionPower);
                telemetry.addData("Flower", isFlowerUp ? "Up" : "Down");
                telemetry.addData("Shooter Target", "%.0f TPS / %.0f RPM",
                        shooterVelocity, System.pollenTpsToRpm(shooterVelocity));
                telemetry.addData("Shooter Actual", "%.0f TPS / %.0f RPM",
                        actualShooterTps, System.pollenTpsToRpm(actualShooterTps));
                telemetry.addData("Shooter Error", "%.0f TPS", shooterErrorTps);
                telemetry.addData("Shooter Power", "%.3f (FF %.3f + P %.3f)",
                        shooterPower, shooterFeedforward, shooterFeedback);
                telemetry.addData("Battery", "%.2f V (x%.3f)",
                        voltage, voltageCompensation);

                telemetry.addData("Pedro pose", "x %.1f, y %.1f, h %.1f deg",
                        robotPose.x(), robotPose.y(), Math.toDegrees(poseHeading));
                telemetry.addData("Target CELL", targetBackCell ? "BACK" : "AUDIENCE");
                telemetry.addData("Target position", "x %.2f, y %.2f",
                        HIVE_X_IN, targetY);
                telemetry.addData("Turret encoder", "%.4f V, wrap %d",
                        encoderVoltage, turretTracker.getWrapCount());
                telemetry.addData("Turret target", "%.1f deg",
                        Math.toDegrees(requestedTurretAngle));
                telemetry.addData("Turret current", "%.1f deg",
                        Math.toDegrees(currentTurretAngle));
                telemetry.addData("Turret error", "%.1f deg",
                        Math.toDegrees(turretError));
                telemetry.addData("Turret power", "%.3f", turretPower);
                telemetry.addData("Turret aimed", aimed);
                telemetry.update();
            }
        } finally {
            robot.stopDrive();
            robot.stopCollect();
            robot.pollenShooter.setPower(0.0);
            robot.pollenTurret.setPower(0.0);
        }
    }

    private static final class TurretEncoderTracker {
        private double previousPhase;
        private int wrapCount;
        private double continuousServoTurns;
        private double zeroServoTurns;

        TurretEncoderTracker(double initialVoltage) {
            previousPhase = voltageToPhase(initialVoltage);
            continuousServoTurns = previousPhase;
            zeroServoTurns = continuousServoTurns;
        }

        void update(double voltage) {
            double phase = voltageToPhase(voltage);
            double phaseChange = phase - previousPhase;
            if (phaseChange < -0.5) {
                wrapCount++;
            } else if (phaseChange > 0.5) {
                wrapCount--;
            }
            continuousServoTurns = wrapCount + phase;
            previousPhase = phase;
        }

        void zero() {
            zeroServoTurns = continuousServoTurns;
        }

        double getTurretAngle() {
            return TURRET_ENCODER_SIGN
                    * (continuousServoTurns - zeroServoTurns)
                    * 2.0
                    * Math.PI
                    / SERVO_TURNS_PER_TURRET_TURN;
        }

        int getWrapCount() {
            return wrapCount;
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

    private static double applyTurretLimits(double power, double turretAngle) {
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
