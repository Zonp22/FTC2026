package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Triganometry extends LinearOpMode {
    private static final double POLLEN_KS = 0.11;
    private static final double POLLEN_KV = 0.00037;
    private static final double POLLEN_KP = 0.00660;
    private static final double NECTAR_KS = 0.035;
    private static final double NECTAR_KV = 0.00039;
    private static final double NECTAR_KP = 0.0062;
    private static final double[] POLLEN_CALIBRATION_DISTANCE_IN = {
            29.65, 30.10, 30.96, 45.10, 46.25, 48.65
    };
    private static final double[] POLLEN_CALIBRATION_RPM = {
            2840, 2860, 2820, 3020, 3000, 3040
    };
    private static final double POLLEN_RPM_STEP = 20.0;
    private static final double SHOOT_WARMUP_SECONDS = 0.0;
    private static final double SHOOT_FEED_SECONDS = 1.3;
    private static final double SHOOT_SEQUENCE_END_SECONDS =
            SHOOT_WARMUP_SECONDS + SHOOT_FEED_SECONDS;
    private static final double SHOOT_FEED_POWER = 0.9;
    private static final double POLLEN_GATE_OPEN_POSITION = 0.45;
    private static final double POLLEN_GATE_CLOSED_POSITION = 1.0;
    private static final double NECTAR_GATE_OPEN_POSITION = 0.0;
    private static final double NECTAR_GATE_CLOSED_POSITION = 1.0;
    private static final double FLOWERS_UP_POSITION = 0.2;
    private static final double FLOWERS_DOWN_POSITION = 1;

    private static final String TURRET_ENCODER_NAME = "pollenturretencoder";

    // Measured red-HIVE aim-point X from the field setup.
    private static final double HIVE_X_IN = 84.2;
    private static final double AUDIENCE_CELL_Y_IN = 53.42;
    private static final double BACK_CELL_Y_IN = 83.28;

    // Pedro pose is measured at the robot's rotational center.
    private static final double START_X_IN = 79.3;
    private static final double START_Y_IN = 8.698754769784433;
    // Robot back faces the audience wall; robot front points toward +Y.
    private static final double START_HEADING_RAD = Math.toRadians(90.0);

    private static final double TURRET_FORWARD_OFFSET_IN = -3.21374;
    private static final double TURRET_LEFT_OFFSET_IN = 0.0;

    private static final double ENCODER_MIN_VOLTAGE = 0.0;
    private static final double ENCODER_MAX_VOLTAGE = 3.236;
    private static final double ENCODER_VALID_MARGIN_VOLTAGE = 0.025;
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.75;

    private static final double TURRET_ENCODER_SIGN = 1.0;
    private static final double TURRET_POWER_SIGN = 1.0;

    private static final double TURRET_KP = 0.9;
    private static final double TURRET_KD = 0.00;
    private static final double TURRET_KS = 0.04;
    private static final double MAX_AUTO_AIM_POWER = 0.40;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double INIT_TURRET_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double START_TURRET_ANGLE_RAD = 0.0;
    private static final double STARTUP_TIMEOUT_SECONDS = 6.0;
    private static final double MIN_TURRET_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double MAX_TURRET_ANGLE_RAD = Math.toRadians(90.0);
    private static final double TURRET_LIMIT_MARGIN_RAD = Math.toRadians(5.0);
    private static final double SOFT_MIN_TURRET_ANGLE_RAD = MIN_TURRET_ANGLE_RAD
            + TURRET_LIMIT_MARGIN_RAD;
    private static final double SOFT_MAX_TURRET_ANGLE_RAD = MAX_TURRET_ANGLE_RAD
            - TURRET_LIMIT_MARGIN_RAD;

    private System robot;
    private boolean isFlowerUp = true;
    private boolean currentA = true;
    private boolean lastA = true;

    private boolean isPollenGateClosed = false;
    private boolean currentB = true;
    private boolean lastB = true;
    private boolean isNectarGateClosed = false;
    private boolean isShooting = false;
    private boolean nectarLastRT = true;
    private boolean nectarCurrentRT = true;
    private boolean nectarLastLT = true;
    private boolean nectarCurrentLT = true;
    private boolean isNectarShooting = false;
    private boolean isFeedSequenceActive = false;
    private boolean previousFeedSequenceButton = false;

    private double shooterVelocity = System.pollenRpmToTps(2940);
    private double nectarShooterVelocity = System.nectarRpmToTps(1400);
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
        robot.nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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

        // Place the pollen turret at its -90-degree reference during INIT.
        // G1 A reapplies that reference if the turret was repositioned by hand.
        while (!isStarted() && !isStopRequested()) {
            encoderVoltage = turretEncoder.getVoltage();
            boolean encoderValid = isEncoderVoltageValid(encoderVoltage);
            if (encoderValid) {
                turretTracker.update(encoderVoltage);
                turretTracker.setCurrentAngle(INIT_TURRET_ANGLE_RAD);
                turretZeroed = true;
            }

            boolean initZeroButton = gamepad1.a;
            if (encoderValid && initZeroButton && !previousInitZeroButton) {
                turretTracker.setCurrentAngle(INIT_TURRET_ANGLE_RAD);
                turretZeroed = true;
            }
            previousInitZeroButton = initZeroButton;

            telemetry.addData("Turret angle", "%.1f deg",
                    Math.toDegrees(turretTracker.getTurretAngle()));
            telemetry.addLine("INIT placement: pollen turret at -90 deg");
            telemetry.addLine("After Start it will move to 0 deg before controls");
            telemetry.update();
            idle();
        }

        robot.pollenTurret.setPower(0.0);
        if (isStopRequested()) {
            return;
        }

        ElapsedTime startupTimer = new ElapsedTime();
        ElapsedTime startupLoopTimer = new ElapsedTime();
        double previousStartupAngle = turretTracker.getTurretAngle();
        boolean turretAtStartAngle = false;
        while (opModeIsActive()
                && startupTimer.seconds() < STARTUP_TIMEOUT_SECONDS) {
            encoderVoltage = turretEncoder.getVoltage();
            boolean encoderValid = isEncoderVoltageValid(encoderVoltage);
            if (!encoderValid || !turretZeroed) {
                break;
            }

            turretTracker.update(encoderVoltage);
            double currentStartupAngle = turretTracker.getTurretAngle();
            double startupError = START_TURRET_ANGLE_RAD - currentStartupAngle;
            if (Math.abs(startupError) <= AIM_TOLERANCE_RAD) {
                turretAtStartAngle = true;
                break;
            }

            double startupDeltaTime = Math.max(startupLoopTimer.seconds(), 0.001);
            startupLoopTimer.reset();
            double startupVelocity = (currentStartupAngle - previousStartupAngle)
                    / startupDeltaTime;
            previousStartupAngle = currentStartupAngle;
            double startupPower = TURRET_KP * startupError
                    - TURRET_KD * startupVelocity
                    + Math.copySign(TURRET_KS, startupError);
            startupPower = Range.clip(
                    startupPower,
                    -MAX_AUTO_AIM_POWER,
                    MAX_AUTO_AIM_POWER
            );
            startupPower = applyTurretLimits(startupPower, currentStartupAngle);
            robot.pollenTurret.setPower(TURRET_POWER_SIGN * startupPower);

            telemetry.addLine("Positioning pollen turret before controls start");
            telemetry.addData("Pollen turret", "%.1f / 0.0 deg",
                    Math.toDegrees(currentStartupAngle));
            telemetry.addData("Startup power", "%.3f", startupPower);
            telemetry.update();
            idle();
        }
        robot.pollenTurret.setPower(0.0);
        boolean startupPositionFailed = !turretAtStartAngle;
        if (startupPositionFailed) {
            telemetry.addLine("WARNING: pollen turret did not fully reach 0 deg");
            telemetry.addLine("Check INIT placement, encoder, and power direction");
            telemetry.update();
        }

        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));
        setFlowers(FLOWERS_UP_POSITION);
        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
        isPollenGateClosed = true;
        isNectarGateClosed = true;
        lastB = gamepad2.b;
        previousFeedSequenceButton = gamepad2.y;
        nectarLastRT = gamepad1.right_trigger_pressed;
        nectarLastLT = gamepad1.left_trigger_pressed;
        robot.imuResetYaw();
        isFlowerUp = true;
        lastA = gamepad2.a;

        ElapsedTime shootingTimer = new ElapsedTime();
        ElapsedTime turretLoopTimer = new ElapsedTime();
        double previousTurretAngle = turretTracker.getTurretAngle();
        boolean targetBackCell = false;
        boolean previousTargetButton = gamepad1.y;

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

                boolean targetButton = gamepad1.y;
                if (targetButton && !previousTargetButton) {
                    targetBackCell = !targetBackCell;
                }
                previousTargetButton = targetButton;
                double targetY = targetBackCell
                        ? BACK_CELL_Y_IN
                        : AUDIENCE_CELL_Y_IN;

                double pollenGoalDistanceIn = Double.NaN;
                double pollenRpmDistanceIn = Double.NaN;
                boolean pollenDistanceClamped = false;
                if (poseValid) {
                    pollenGoalDistanceIn = Math.hypot(
                            HIVE_X_IN - turretX,
                            targetY - turretY
                    );
                    pollenRpmDistanceIn = Range.clip(
                            pollenGoalDistanceIn,
                            POLLEN_CALIBRATION_DISTANCE_IN[0],
                            POLLEN_CALIBRATION_DISTANCE_IN[
                                    POLLEN_CALIBRATION_DISTANCE_IN.length - 1]
                    );
                    pollenDistanceClamped = pollenGoalDistanceIn
                            != pollenRpmDistanceIn;
                    double pollenTargetRpm = interpolatePollenRpm(
                            pollenRpmDistanceIn
                    );
                    pollenTargetRpm = Math.round(
                            pollenTargetRpm / POLLEN_RPM_STEP
                    ) * POLLEN_RPM_STEP;
                    shooterVelocity = System.pollenRpmToTps(pollenTargetRpm);
                }

                double targetFieldBearing = Math.atan2(
                        targetY - turretY,
                        HIVE_X_IN - turretX
                );
                double requestedTurretAngle = wrapRadians(
                        targetFieldBearing - poseHeading
                );
                boolean targetWithinLimits = requestedTurretAngle
                        >= SOFT_MIN_TURRET_ANGLE_RAD
                        && requestedTurretAngle <= SOFT_MAX_TURRET_ANGLE_RAD;
                double targetTurretAngle = Range.clip(
                        requestedTurretAngle,
                        SOFT_MIN_TURRET_ANGLE_RAD,
                        SOFT_MAX_TURRET_ANGLE_RAD
                );
                double turretError = targetTurretAngle - currentTurretAngle;

                double turretPower = 0.0;

                if (encoderValid && turretZeroed && poseValid) {
                    if (Math.abs(turretError) > AIM_TOLERANCE_RAD) {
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

                if (gamepad1.leftBumperWasPressed()) {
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

                boolean feedSequenceStoppedThisLoop = false;
                boolean feedSequenceButton = gamepad2.y;
                if (feedSequenceButton && !previousFeedSequenceButton) {
                    if (isFeedSequenceActive) {
                        isFeedSequenceActive = false;
                        feedSequenceStoppedThisLoop = true;
                        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
                        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
                        isPollenGateClosed = true;
                        isNectarGateClosed = true;
                    } else {
                        isFeedSequenceActive = true;
                        shootingTimer.reset();
                        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
                        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
                        isPollenGateClosed = true;
                        isNectarGateClosed = true;
                    }
                }
                previousFeedSequenceButton = feedSequenceButton;

                double shootingElapsedTime = isFeedSequenceActive
                        ? shootingTimer.seconds()
                        : 0.0;
                double shootingCollectionPower = 0.0;
                if (isFeedSequenceActive) {
                    if (shootingElapsedTime >= SHOOT_SEQUENCE_END_SECONDS) {
                        isFeedSequenceActive = false;
                        feedSequenceStoppedThisLoop = true;
                        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
                        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
                        isPollenGateClosed = true;
                        isNectarGateClosed = true;
                    } else if (shootingElapsedTime >= SHOOT_WARMUP_SECONDS) {
                        robot.setPollenGate(POLLEN_GATE_OPEN_POSITION);
                        robot.setNectarGate(NECTAR_GATE_OPEN_POSITION);
                        isPollenGateClosed = false;
                        isNectarGateClosed = false;
                        shootingCollectionPower = SHOOT_FEED_POWER;
                    } else {
                        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
                        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
                        isPollenGateClosed = true;
                        isNectarGateClosed = true;
                    }
                }

                double intakePower;
                double transferPower;
                if (isFeedSequenceActive || feedSequenceStoppedThisLoop) {
                    intakePower = shootingCollectionPower;
                    transferPower = shootingCollectionPower;
                } else {
                    intakePower = -gamepad2.left_stick_y;
                    if (Math.abs(intakePower) < 0.05) {
                        intakePower = 0.0;
                    }
                    transferPower = intakePower;
                }
                robot.intake(intakePower);
                robot.transfer(transferPower);

                currentA = gamepad2.a;
                if (currentA != lastA) {
                    lastA = currentA;
                    if (!currentA) {
                        setFlowers(isFlowerUp
                                ? FLOWERS_DOWN_POSITION
                                : FLOWERS_UP_POSITION);
                        isFlowerUp = !isFlowerUp;
                    }
                }

                currentB = gamepad2.b;
                if (!isFeedSequenceActive
                        && !feedSequenceStoppedThisLoop
                        && currentB != lastB) {
                    if (!currentB) {
                        robot.setPollenGate(isPollenGateClosed
                                ? POLLEN_GATE_OPEN_POSITION
                                : POLLEN_GATE_CLOSED_POSITION);
                        robot.setNectarGate(isPollenGateClosed
                                ? NECTAR_GATE_OPEN_POSITION
                                : NECTAR_GATE_CLOSED_POSITION);
                        isPollenGateClosed = !isPollenGateClosed;
                        isNectarGateClosed = isPollenGateClosed;
                    }
                }
                lastB = currentB;

                boolean manualShootButtonPressed = gamepad2.rightBumperWasPressed();
                if (manualShootButtonPressed) {
                    isShooting = !isShooting;
                }

                nectarCurrentRT = gamepad1.right_trigger_pressed;
                if (nectarCurrentRT != nectarLastRT) {
                    nectarLastRT = nectarCurrentRT;
                    if (!nectarCurrentRT) {
                        nectarShooterVelocity = Math.min(
                                System.nectarRpmToTps(6000),
                                nectarShooterVelocity + System.nectarRpmToTps(20)
                        );
                    }
                }

                nectarCurrentLT = gamepad1.left_trigger_pressed;
                if (nectarCurrentLT != nectarLastLT) {
                    nectarLastLT = nectarCurrentLT;
                    if (!nectarCurrentLT) {
                        nectarShooterVelocity = Math.max(
                                0.0,
                                nectarShooterVelocity - System.nectarRpmToTps(20)
                        );
                    }
                }

                if (gamepad1.rightBumperWasPressed()) {
                    isNectarShooting = !isNectarShooting;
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

                double actualNectarShooterTps = robot.nectarShooter.getVelocity();
                double nectarShooterErrorTps = nectarShooterVelocity
                        - actualNectarShooterTps;
                double nectarShooterFeedforward = 0.0;
                double nectarShooterFeedback = 0.0;
                double nectarShooterPower = 0.0;
                double nectarVoltageCompensation = 1.0;

                if (isNectarShooting) {
                    if (nectarShooterVelocity == 0.0) {
                        nectarShooterPower = manualPower;
                    } else {
                        nectarShooterFeedforward = NECTAR_KS
                                * Math.signum(nectarShooterVelocity)
                                + NECTAR_KV * nectarShooterVelocity;
                        nectarShooterFeedback = NECTAR_KP
                                * nectarShooterErrorTps;
                        nectarShooterPower = nectarShooterFeedforward
                                + nectarShooterFeedback;

                        if (voltage > 0.0 && Double.isFinite(voltage)) {
                            nectarVoltageCompensation = 12.0 / voltage;
                            nectarShooterPower *= nectarVoltageCompensation;
                        }
                    }

                    nectarShooterPower = Range.clip(
                            nectarShooterPower,
                            0.0,
                            1.0
                    );
                    robot.nectarShooter.setPower(nectarShooterPower);
                } else {
                    robot.nectarShooter.setPower(0.0);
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
                telemetry.addData(
                        "Nectar Gate",
                        robot.nectarGate.getPosition() >= 0.75 ? "Close" : "Open"
                );
                telemetry.addData("Robot-center Y", "%.1f in", robotPose.y());
                telemetry.addData("Intake Power", "%.2f", intakePower);
                telemetry.addData("Transfer Power", "%.2f", transferPower);
                telemetry.addData("Pollen Flywheel", isShooting ? "ON" : "OFF");
                telemetry.addData("Nectar Flywheel",
                        isNectarShooting ? "ON" : "OFF");
                telemetry.addData("Feed sequence", isFeedSequenceActive
                        ? String.format("%.2f / %.2f s",
                                shootingElapsedTime,
                                SHOOT_SEQUENCE_END_SECONDS)
                        : "IDLE");
                telemetry.addData("Flowers", "%s (L %.2f, R %.2f)",
                        isFlowerUp ? "Up" : "Down",
                        robot.flowerL.getPosition(),
                        robot.flowerR.getPosition());
                if (poseValid) {
                    telemetry.addData("Pollen Goal Distance", "%.2f in%s",
                            pollenGoalDistanceIn,
                            pollenDistanceClamped ? " (CLAMPED)" : "");
                    telemetry.addData("Pollen RPM Distance", "%.2f in",
                            pollenRpmDistanceIn);
                } else {
                    telemetry.addLine("Pollen auto RPM: invalid pose, holding last target");
                }
                telemetry.addData("Pollen Shooter Target", "%.0f TPS / %.0f RPM",
                        shooterVelocity, System.pollenTpsToRpm(shooterVelocity));
                telemetry.addData("Pollen Shooter Actual", "%.0f TPS / %.0f RPM",
                        actualShooterTps, System.pollenTpsToRpm(actualShooterTps));
                telemetry.addData("Pollen Shooter Error", "%.0f TPS", shooterErrorTps);
                telemetry.addData("Pollen Shooter Power", "%.3f (FF %.3f + P %.3f)",
                        shooterPower, shooterFeedforward, shooterFeedback);
                telemetry.addData("Nectar Shooter Target", "%.0f TPS / %.0f RPM",
                        nectarShooterVelocity,
                        System.nectarTpsToRpm(nectarShooterVelocity));
                telemetry.addData("Nectar Shooter Actual", "%.0f TPS / %.0f RPM",
                        actualNectarShooterTps,
                        System.nectarTpsToRpm(actualNectarShooterTps));
                telemetry.addData("Nectar Shooter Error", "%.0f TPS",
                        nectarShooterErrorTps);
                telemetry.addData("Nectar Shooter Power", "%.3f (FF %.3f + P %.3f)",
                        nectarShooterPower,
                        nectarShooterFeedforward,
                        nectarShooterFeedback);
                telemetry.addData("Battery", "%.2f V (P x%.3f, N x%.3f)",
                        voltage, voltageCompensation, nectarVoltageCompensation);

                telemetry.addData("Pedro pose", "x %.1f, y %.1f, h %.1f deg",
                        robotPose.x(), robotPose.y(), Math.toDegrees(poseHeading));
                telemetry.addData("Startup position",
                        startupPositionFailed ? "FAILED - CONTINUING" : "READY");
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
                telemetry.addData("Aim gates", "encoder %s, zeroed %s, pose %s, limits %s",
                        encoderValid, turretZeroed, poseValid, targetWithinLimits);
                telemetry.addData("Turret aimed", aimed);
                telemetry.update();
            }
        } finally {
            robot.stopDrive();
            robot.stopCollect();
            robot.pollenShooter.setPower(0.0);
            robot.nectarShooter.setPower(0.0);
            robot.pollenTurret.setPower(0.0);
            robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
            robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
        }
    }

    private void setFlowers(double position) {
        robot.flowerL.setPosition(1.0 - position);
        robot.flowerR.setPosition(position);
    }

    private static final class TurretEncoderTracker {
        private double previousPhase;
        private int wrapCount;
        private double continuousServoTurns;
        private double zeroServoTurns;
        private double referenceAngleRad;

        TurretEncoderTracker(double initialVoltage) {
            previousPhase = voltageToPhase(initialVoltage);
            continuousServoTurns = previousPhase;
            zeroServoTurns = continuousServoTurns;
            referenceAngleRad = 0.0;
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
            setCurrentAngle(0.0);
        }

        void setCurrentAngle(double angleRad) {
            zeroServoTurns = continuousServoTurns;
            referenceAngleRad = angleRad;
        }

        double getTurretAngle() {
            return referenceAngleRad
                    + TURRET_ENCODER_SIGN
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
        if ((turretAngle <= SOFT_MIN_TURRET_ANGLE_RAD && power < 0.0)
                || (turretAngle >= SOFT_MAX_TURRET_ANGLE_RAD && power > 0.0)) {
            return 0.0;
        }
        return power;
    }

    private static double interpolatePollenRpm(double distanceIn) {
        if (distanceIn <= POLLEN_CALIBRATION_DISTANCE_IN[0]) {
            return POLLEN_CALIBRATION_RPM[0];
        }

        for (int i = 1; i < POLLEN_CALIBRATION_DISTANCE_IN.length; i++) {
            if (distanceIn <= POLLEN_CALIBRATION_DISTANCE_IN[i]) {
                double lowerDistance = POLLEN_CALIBRATION_DISTANCE_IN[i - 1];
                double upperDistance = POLLEN_CALIBRATION_DISTANCE_IN[i];
                double interpolation = (distanceIn - lowerDistance)
                        / (upperDistance - lowerDistance);
                return POLLEN_CALIBRATION_RPM[i - 1]
                        + interpolation
                        * (POLLEN_CALIBRATION_RPM[i]
                        - POLLEN_CALIBRATION_RPM[i - 1]);
            }
        }

        return POLLEN_CALIBRATION_RPM[POLLEN_CALIBRATION_RPM.length - 1];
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


