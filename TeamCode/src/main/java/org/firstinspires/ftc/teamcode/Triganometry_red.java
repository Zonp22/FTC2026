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

@TeleOp(name = "Triganometry red", group = "Main")
public class Triganometry_red extends LinearOpMode {
    private static final double POLLEN_KS = 0.1;
    private static final double POLLEN_KV = 0.00035;
    private static final double POLLEN_KP = 0.00550;
    private static final double NECTAR_KS = 0.035;
    private static final double NECTAR_KV = 0.00037;
    private static final double NECTAR_KP = 0.00350;
    private static final double POLLEN_TARGET_RPM = 2800.0;
    private static final double POLLEN_GATE_OPEN_POSITION = 0.45;
    private static final double POLLEN_GATE_CLOSED_POSITION = 1.0;
    private static final double NECTAR_GATE_OPEN_POSITION = 0.0;
    private static final double NECTAR_GATE_CLOSED_POSITION = 1.0;
    private static final double FLOWERS_UP_POSITION = 0.1;
    private static final double FLOWERS_DOWN_POSITION = 1;

    private static final String TURRET_ENCODER_NAME = "pollenturretencoder";

    // Measured red-HIVE aim-point X from the field setup.
    private static final double HIVE_X_IN = 57.5;
    private static final double AUDIENCE_CELL_Y_IN = 61;
    private static final double BACK_CELL_Y_IN = 83;

    // Pedro pose is measured at the robot's rotational center.
    private static final double START_X_IN = 133.7;
    private static final double START_Y_IN = 8.6;
    // Matches the final pose of AutoTestRed1 Path 3.
    private static final double START_HEADING_RAD = 180;

    private static final double TURRET_FORWARD_OFFSET_IN = -3.21374;
    private static final double TURRET_LEFT_OFFSET_IN = 0.0;

    private static final double ENCODER_MIN_VOLTAGE = 0.0;
    private static final double ENCODER_MAX_VOLTAGE = 3.236;
    private static final double ENCODER_VALID_MARGIN_VOLTAGE = 0.025;
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.75;

    private static final double TURRET_ENCODER_SIGN = 1.0;
    private static final double TURRET_POWER_SIGN = 1.0;

    private static final double TURRET_KP = 0.8;
    private static final double TURRET_KD = 0.00;
    private static final double TURRET_KS = 0.04;
    private static final double MAX_AUTO_AIM_POWER = 0.6;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(1.0);
    private static final double INIT_TURRET_ANGLE_RAD = Math.toRadians(-90);
    private static final double START_TURRET_ANGLE_RAD = 0.0;
    private static final double STARTUP_TIMEOUT_SECONDS = 6.0;
    private static final double MIN_TURRET_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double MAX_TURRET_ANGLE_RAD = Math.toRadians(85);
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
    private boolean nectarLastRT = true;
    private boolean nectarCurrentRT = true;
    private boolean nectarLastLT = true;
    private boolean nectarCurrentLT = true;
    private boolean previousFeedSequenceButton = false;

    private final double shooterVelocity = System.pollenRpmToTps(POLLEN_TARGET_RPM);
    private double nectarShooterVelocity = System.nectarRpmToTps(1440);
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

        // AutoTestRed1 ends with the pollen turret at its 0-degree reference.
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
            telemetry.addLine("INIT placement: pollen turret at 0 deg");
            telemetry.addLine("After Start it will lock onto the closer cell");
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

        ElapsedTime turretLoopTimer = new ElapsedTime();
        double previousTurretAngle = turretTracker.getTurretAngle();
        boolean targetBackCell = true;
        boolean targetCellSelected = false;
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

                double audienceCellDistance = Math.hypot(
                        HIVE_X_IN - turretX,
                        AUDIENCE_CELL_Y_IN - turretY
                );
                double backCellDistance = Math.hypot(
                        HIVE_X_IN - turretX,
                        BACK_CELL_Y_IN - turretY
                );
                if (!targetCellSelected) {
                    targetBackCell = backCellDistance < audienceCellDistance;
                    targetCellSelected = true;
                }
                boolean targetButton = gamepad1.y;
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

                robot.updateShootingSequence();
                boolean feedSequenceButton = gamepad2.y;
                if (feedSequenceButton && !previousFeedSequenceButton) {
                    robot.toggleShootingSequence();
                }
                previousFeedSequenceButton = feedSequenceButton;

                boolean isFeedSequenceActive = robot.isShootingSequenceActive();
                boolean feedSequenceStoppedThisLoop =
                        robot.shootingSequenceStoppedThisLoop();
                double shootingElapsedTime =
                        robot.getShootingSequenceElapsedSeconds();
                if (isFeedSequenceActive || feedSequenceStoppedThisLoop) {
                    boolean sequenceGatesClosed =
                            robot.areShootingSequenceGatesClosed();
                    isPollenGateClosed = sequenceGatesClosed;
                    isNectarGateClosed = sequenceGatesClosed;
                }

                double intakePower;
                double transferPower;
                if (isFeedSequenceActive || feedSequenceStoppedThisLoop) {
                    intakePower = robot.intake.getPower();
                    transferPower = robot.transfer.getPower();
                } else {
                    intakePower = -gamepad2.left_stick_y;
                    if (Math.abs(intakePower) < 0.05) {
                        intakePower = 0.0;
                    }
                    transferPower = intakePower;
                    robot.intake(intakePower);
                    robot.transfer(transferPower);
                }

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

                double actualShooterTps = robot.pollenShooter.getVelocity();
                double shooterErrorTps = shooterVelocity - actualShooterTps;
                double shooterFeedforward = 0.0;
                double shooterFeedback = 0.0;
                double shooterPower = 0.0;
                double voltageCompensation = 1.0;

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

                double actualNectarShooterTps = robot.nectarShooter.getVelocity();
                double nectarShooterErrorTps = nectarShooterVelocity
                        - actualNectarShooterTps;
                double nectarShooterFeedforward = 0.0;
                double nectarShooterFeedback = 0.0;
                double nectarShooterPower = 0.0;
                double nectarVoltageCompensation = 1.0;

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
                telemetry.addData("Pollen Flywheel", "ON (continuous)");
                telemetry.addData("Nectar Flywheel", "ON (continuous)");
                telemetry.addData("Feed sequence", isFeedSequenceActive
                        ? String.format("%.2f / %.2f s",
                        shootingElapsedTime,
                        robot.getShootingSequenceDurationSeconds())
                        : "IDLE");
                telemetry.addData("Flowers", "%s (L %.2f, R %.2f)",
                        isFlowerUp ? "Up" : "Down",
                        robot.flowerL.getPosition(),
                        robot.flowerR.getPosition());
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
                telemetry.addData("Target CELL", "%s (Y switches)",
                        targetBackCell ? "BACK" : "AUDIENCE");
                telemetry.addData("Cell distances", "audience %.1f, back %.1f in",
                        audienceCellDistance, backCellDistance);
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
            robot.cancelShootingSequence();
            robot.pollenShooter.setPower(0.0);
            robot.nectarShooter.setPower(0.0);
            robot.pollenTurret.setPower(0.0);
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


