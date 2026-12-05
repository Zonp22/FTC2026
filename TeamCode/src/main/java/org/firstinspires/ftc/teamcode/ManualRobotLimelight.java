package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "ManualRobotLimelight", group = "Main")
public class ManualRobotLimelight extends LinearOpMode {
    private static final double POLLEN_KS = 0.04;
    private static final double POLLEN_KV = 0.00037;
    private static final double POLLEN_KP = 0.0053;
    private static final double NECTAR_KS = 0.1;
    private static final double NECTAR_KV = 0.00064;
    private static final double NECTAR_KP = 0.012;

    private static final double POLLEN_ANGLE_STEP = 0.01;
    private static final double NECTAR_ANGLE_STEP = 0.01;
    private static final double CLOSE_SHOT_Y_THRESHOLD_IN = 16.5;
    private static final double CLOSE_SHOT_ANGLE_POSITION = 0.05;

    private static final double SHOOT_REVERSE_SECONDS = 0.2;
    private static final double SHOOT_REVERSE_POWER = -0.5;
    private static final double SHOOT_WARMUP_SECONDS = 1.5;
    private static final double SHOOT_FEED_SECONDS = 3.0;
    private static final double SHOOT_SEQUENCE_END_SECONDS =
            SHOOT_WARMUP_SECONDS + SHOOT_FEED_SECONDS;
    private static final double SHOOT_COLLECTION_POWER = 0.9;

    private static final double POLLEN_GATE_OPEN_POSITION = 0.45;
    private static final double POLLEN_GATE_CLOSED_POSITION = 1.0;
    private static final double NECTAR_GATE_OPEN_POSITION = 0.45;
    private static final double NECTAR_GATE_CLOSED_POSITION = 1.0;

    private static final String LIMELIGHT_NAME = "limelight";
    private static final int AUDIENCE_PIPELINE = 0;
    private static final int BACK_PIPELINE = 1;
    private static final int AUDIENCE_LEFT_TAG_ID = 39;
    private static final int AUDIENCE_RIGHT_TAG_ID = 40;
    private static final int BACK_LEFT_TAG_ID = 43;
    private static final int BACK_RIGHT_TAG_ID = 44;
    private static final long MAX_VISION_STALENESS_MS = 250;

    // Limelight tx is positive when the target is to the camera's right.
    // Positive drivetrain rx is expected to rotate the robot to the right.
    private static final double ROBOT_AIM_TX_SIGN = 1.0;
    private static final double ROBOT_AIM_KP = 0.025;
    private static final double ROBOT_AIM_KS = 0.08;
    private static final double MAX_ROBOT_AIM_TURN = 0.45;
    private static final double ROBOT_AIM_TOLERANCE_DEG = 1.5;

    private static final String POLLEN_TURRET_ENCODER_NAME = "pollenturretencoder";
    private static final double POLLEN_ENCODER_MIN_VOLTAGE = 0.0;
    private static final double POLLEN_ENCODER_MAX_VOLTAGE = 3.244;
    private static final double ENCODER_VALID_MARGIN_VOLTAGE = 0.05;
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.75;
    private static final double POLLEN_TURRET_ENCODER_SIGN = 1.0;
    private static final double POLLEN_TURRET_POWER_SIGN = 1.0;
    private static final double POLLEN_HOLD_KP = 0.85;
    private static final double POLLEN_HOLD_KD = 0.0;
    private static final double POLLEN_HOLD_KS = 0.04;
    private static final double MAX_POLLEN_HOLD_POWER = 1.0;
    private static final double POLLEN_HOLD_TOLERANCE_RAD = Math.toRadians(1.0);

    private static final double START_X_IN = 8.2638;
    private static final double START_Y_IN = 7.95276;
    private static final double START_HEADING_RAD = 0.0;

    private System robot;
    private boolean isCounting = false;
    private boolean isFlowerUp = true;
    private boolean currentA = true;
    private boolean lastA = true;

    private boolean isPollenGateClosed = true;
    private boolean currentB = true;
    private boolean lastB = true;
    private boolean isNectarGateClosed = true;
    private boolean nectarCurrentB = true;
    private boolean nectarLastB = true;

    private boolean lastRT = true;
    private boolean currentRT = true;
    private boolean lastLT = true;
    private boolean currentLT = true;
    private boolean nectarLastRT = true;
    private boolean nectarCurrentRT = true;
    private boolean nectarLastLT = true;
    private boolean nectarCurrentLT = true;

    private boolean shootersEnabled = false;
    private boolean previousShootButton = false;
    private boolean isFeedSequenceActive = false;
    private boolean previousFeedSequenceButton = false;
    private boolean previousPollenAngleUp = false;
    private boolean previousPollenAngleDown = false;
    private boolean previousNectarAngleUp = false;
    private boolean previousNectarAngleDown = false;

    private double pollenShooterVelocity = System.pollenRpmToTps(1400);
    private double nectarShooterVelocity = System.nectarRpmToTps(1400);
    private double collectionPower = 1.0;
    private double pollenAnglePosition = 0.0;
    private double nectarAnglePosition = 0.0;

    @Override
    public void runOpMode() {
        robot = new System();
        robot.motorSetup(hardwareMap, robot.motorConfigs);
        robot.servoSetup(hardwareMap, robot.servoConfigs);
        robot.setDirection(robot.motorReverses);
        robot.setEncoder(robot.motorEncodes);

        robot.pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.nectarShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        robot.imuSetup(
                hardwareMap,
                robot.imuConfig,
                RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        );

        AnalogInput pollenTurretEncoder = hardwareMap.get(
                AnalogInput.class,
                POLLEN_TURRET_ENCODER_NAME
        );
        double pollenEncoderVoltage = pollenTurretEncoder.getVoltage();
        TurretEncoderTracker pollenTurretTracker = new TurretEncoderTracker(
                pollenEncoderVoltage,
                POLLEN_TURRET_ENCODER_SIGN,
                POLLEN_ENCODER_MIN_VOLTAGE,
                POLLEN_ENCODER_MAX_VOLTAGE
        );
        robot.pollenTurret.setPower(0.0);

        Limelight3A limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(AUDIENCE_PIPELINE);
        limelight.start();

        PinpointLocalizer localizer = new PinpointLocalizer(
                hardwareMap,
                Constants.localizerConfig
        );
        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));

        while (!isStarted() && !isStopRequested()) {
            pollenEncoderVoltage = pollenTurretEncoder.getVoltage();
            boolean pollenEncoderValid = isEncoderVoltageValid(
                    pollenEncoderVoltage,
                    POLLEN_ENCODER_MIN_VOLTAGE,
                    POLLEN_ENCODER_MAX_VOLTAGE
            );
            if (pollenEncoderValid) {
                pollenTurretTracker.update(pollenEncoderVoltage);
            }
            LLResult initResult = limelight.getLatestResult();
            telemetry.addLine("G1 RB: hold for robot target lock");
            telemetry.addLine("G2 Y: switch audience/back target pair");
            telemetry.addData("Limelight", initResult != null && initResult.isValid()
                    ? "TARGET DATA" : "NO TARGET");
            telemetry.addData("Pollen hold encoder", "%.4f V (%s)",
                    pollenEncoderVoltage,
                    pollenEncoderValid ? "VALID" : "INVALID");
            telemetry.addLine("Place pollen turret by hand now; Start locks this position");
            telemetry.update();
            idle();
        }

        if (isStopRequested()) {
            limelight.stop();
            robot.pollenTurret.setPower(0.0);
            return;
        }

        pollenEncoderVoltage = pollenTurretEncoder.getVoltage();
        boolean pollenHoldZeroed = isEncoderVoltageValid(
                pollenEncoderVoltage,
                POLLEN_ENCODER_MIN_VOLTAGE,
                POLLEN_ENCODER_MAX_VOLTAGE
        );
        if (pollenHoldZeroed) {
            pollenTurretTracker.update(pollenEncoderVoltage);
            pollenTurretTracker.setCurrentAngle(0.0);
        }

        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));
        robot.setFlower(1.0);
        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
        robot.setPollenAngle(pollenAnglePosition);
        robot.setNectarAngle(nectarAnglePosition);
        robot.imuResetYaw();
        isFlowerUp = robot.flowerR.getPosition() > 0.75;

        ElapsedTime intakeTimer = new ElapsedTime();
        ElapsedTime shootingTimer = new ElapsedTime();
        ElapsedTime pollenHoldLoopTimer = new ElapsedTime();
        double previousPollenTurretAngle = pollenTurretTracker.getTurretAngle();
        boolean targetBackSide = false;
        boolean previousTargetButton = false;

        try {
            while (opModeIsActive()) {
                double voltage = robot.getBatteryVoltage(hardwareMap);
                localizer.update();
                Pose robotPose = localizer.pose();

                pollenEncoderVoltage = pollenTurretEncoder.getVoltage();
                boolean pollenEncoderValid = isEncoderVoltageValid(
                        pollenEncoderVoltage,
                        POLLEN_ENCODER_MIN_VOLTAGE,
                        POLLEN_ENCODER_MAX_VOLTAGE
                );
                if (pollenEncoderValid) {
                    pollenTurretTracker.update(pollenEncoderVoltage);
                }
                double currentPollenTurretAngle = pollenTurretTracker.getTurretAngle();
                double pollenHoldDeltaTime = Math.max(
                        pollenHoldLoopTimer.seconds(),
                        0.001
                );
                pollenHoldLoopTimer.reset();
                double pollenTurretVelocity = (currentPollenTurretAngle
                        - previousPollenTurretAngle) / pollenHoldDeltaTime;
                previousPollenTurretAngle = currentPollenTurretAngle;
                double pollenHoldError = -currentPollenTurretAngle;
                double pollenHoldPower = 0.0;
                if (pollenHoldZeroed
                        && pollenEncoderValid
                        && Math.abs(pollenHoldError) > POLLEN_HOLD_TOLERANCE_RAD) {
                    pollenHoldPower = POLLEN_HOLD_KP * pollenHoldError
                            - POLLEN_HOLD_KD * pollenTurretVelocity
                            + Math.copySign(POLLEN_HOLD_KS, pollenHoldError);
                    pollenHoldPower = Range.clip(
                            pollenHoldPower,
                            -MAX_POLLEN_HOLD_POWER,
                            MAX_POLLEN_HOLD_POWER
                    );
                }
                robot.pollenTurret.setPower(
                        POLLEN_TURRET_POWER_SIGN * pollenHoldPower
                );

                boolean targetButton = gamepad2.y;
                if (targetButton && !previousTargetButton) {
                    targetBackSide = !targetBackSide;
                    limelight.pipelineSwitch(
                            targetBackSide ? BACK_PIPELINE : AUDIENCE_PIPELINE
                    );
                }
                previousTargetButton = targetButton;

                int activePipeline = targetBackSide
                        ? BACK_PIPELINE : AUDIENCE_PIPELINE;
                int activeLeftTagId = targetBackSide
                        ? BACK_LEFT_TAG_ID : AUDIENCE_LEFT_TAG_ID;
                int activeRightTagId = targetBackSide
                        ? BACK_RIGHT_TAG_ID : AUDIENCE_RIGHT_TAG_ID;

                LLResult visionResult = limelight.getLatestResult();
                double leftTagTxDegrees = Double.NaN;
                double rightTagTxDegrees = Double.NaN;
                boolean visionResultValid = visionResult != null
                        && visionResult.isValid()
                        && visionResult.getPipelineIndex() == activePipeline
                        && visionResult.getStaleness() <= MAX_VISION_STALENESS_MS;

                if (visionResultValid) {
                    for (LLResultTypes.FiducialResult fiducial
                            : visionResult.getFiducialResults()) {
                        if (fiducial.getFiducialId() == activeLeftTagId) {
                            leftTagTxDegrees = fiducial.getTargetXDegrees();
                        } else if (fiducial.getFiducialId() == activeRightTagId) {
                            rightTagTxDegrees = fiducial.getTargetXDegrees();
                        }
                    }
                }

                boolean targetPairVisible = Double.isFinite(leftTagTxDegrees)
                        && Double.isFinite(rightTagTxDegrees);
                double averageTxDegrees = targetPairVisible
                        ? (leftTagTxDegrees + rightTagTxDegrees) / 2.0
                        : 0.0;
                boolean targetLocked = targetPairVisible
                        && Math.abs(averageTxDegrees) <= ROBOT_AIM_TOLERANCE_DEG;
                boolean robotLockHeld = gamepad1.right_bumper;
                double robotAimTurnPower = 0.0;
                if (robotLockHeld && targetPairVisible && !targetLocked) {
                    double signedErrorDegrees = averageTxDegrees * ROBOT_AIM_TX_SIGN;
                    robotAimTurnPower = ROBOT_AIM_KP * signedErrorDegrees
                            + Math.copySign(ROBOT_AIM_KS, signedErrorDegrees);
                    robotAimTurnPower = Range.clip(
                            robotAimTurnPower,
                            -MAX_ROBOT_AIM_TURN,
                            MAX_ROBOT_AIM_TURN
                    );
                }

                if (gamepad1.left_bumper) {
                    robot.imuResetYaw();
                }

                double driveHeading = robot.getHeading();
                double y = -gamepad1.left_stick_y;
                double x = gamepad1.left_stick_x;
                double rx = robotLockHeld
                        ? robotAimTurnPower
                        : gamepad1.right_stick_x * 0.8;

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

                boolean pollenAngleUp = gamepad2.dpad_up;
                boolean pollenAngleDown = gamepad2.dpad_down;
                if (pollenAngleUp && !previousPollenAngleUp) {
                    pollenAnglePosition += POLLEN_ANGLE_STEP;
                } else if (pollenAngleDown && !previousPollenAngleDown) {
                    pollenAnglePosition -= POLLEN_ANGLE_STEP;
                }
                previousPollenAngleUp = pollenAngleUp;
                previousPollenAngleDown = pollenAngleDown;
                pollenAnglePosition = Range.clip(pollenAnglePosition, 0.0, 1.0);
                boolean closeShotAngleOverride = robotPose.y()
                        < CLOSE_SHOT_Y_THRESHOLD_IN;
                double commandedPollenAngle = closeShotAngleOverride
                        ? CLOSE_SHOT_ANGLE_POSITION
                        : pollenAnglePosition;
                robot.setPollenAngle(commandedPollenAngle);

                boolean nectarAngleUp = gamepad1.dpad_up;
                boolean nectarAngleDown = gamepad1.dpad_down;
                if (nectarAngleUp && !previousNectarAngleUp) {
                    nectarAnglePosition += NECTAR_ANGLE_STEP;
                } else if (nectarAngleDown && !previousNectarAngleDown) {
                    nectarAnglePosition -= NECTAR_ANGLE_STEP;
                }
                previousNectarAngleUp = nectarAngleUp;
                previousNectarAngleDown = nectarAngleDown;
                nectarAnglePosition = Range.clip(nectarAnglePosition, 0.0, 1.0);
                robot.setNectarAngle(nectarAnglePosition);

                boolean shootButton = gamepad2.right_bumper;
                if (shootButton && !previousShootButton) {
                    shootersEnabled = !shootersEnabled;
                }
                previousShootButton = shootButton;

                boolean feedSequenceStoppedThisLoop = false;
                boolean feedSequenceButton = gamepad1.y;
                if (feedSequenceButton && !previousFeedSequenceButton) {
                    if (isFeedSequenceActive) {
                        isFeedSequenceActive = false;
                        feedSequenceStoppedThisLoop = true;
                        closeBothGates();
                    } else {
                        isFeedSequenceActive = true;
                        shootingTimer.reset();
                    }
                }
                previousFeedSequenceButton = feedSequenceButton;

                double feedSequenceTime = isFeedSequenceActive
                        ? shootingTimer.seconds() : 0.0;
                double sequenceCollectionPower = 0.0;
                if (isFeedSequenceActive) {
                    if (feedSequenceTime >= SHOOT_SEQUENCE_END_SECONDS) {
                        isFeedSequenceActive = false;
                        feedSequenceStoppedThisLoop = true;
                        closeBothGates();
                    } else if (feedSequenceTime < SHOOT_REVERSE_SECONDS) {
                        closeBothGates();
                        sequenceCollectionPower = SHOOT_REVERSE_POWER;
                    } else {
                        openBothGates();
                        if (feedSequenceTime >= SHOOT_WARMUP_SECONDS) {
                            sequenceCollectionPower = SHOOT_COLLECTION_POWER;
                        }
                    }
                }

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

                double intakePower;
                double transferPower;
                if (isFeedSequenceActive || feedSequenceStoppedThisLoop) {
                    intakePower = sequenceCollectionPower;
                    transferPower = sequenceCollectionPower;
                } else {
                    intakePower = isCounting
                            ? -0.5 : (collecting ? collectionPower : 0.0);
                    transferPower = isCounting
                            ? -0.5 : (collecting ? collectionPower : 0.0);
                }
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
                if (!isFeedSequenceActive
                        && !feedSequenceStoppedThisLoop
                        && currentB != lastB
                        && !currentB) {
                    robot.setPollenGate(isPollenGateClosed
                            ? POLLEN_GATE_OPEN_POSITION
                            : POLLEN_GATE_CLOSED_POSITION);
                    isPollenGateClosed = !isPollenGateClosed;
                }
                lastB = currentB;

                nectarCurrentB = gamepad1.b;
                if (!isFeedSequenceActive
                        && !feedSequenceStoppedThisLoop
                        && nectarCurrentB != nectarLastB
                        && !nectarCurrentB) {
                    robot.setNectarGate(isNectarGateClosed
                            ? NECTAR_GATE_OPEN_POSITION
                            : NECTAR_GATE_CLOSED_POSITION);
                    isNectarGateClosed = !isNectarGateClosed;
                }
                nectarLastB = nectarCurrentB;

                currentRT = gamepad2.right_trigger_pressed;
                if (currentRT != lastRT) {
                    lastRT = currentRT;
                    if (!currentRT) {
                        pollenShooterVelocity = Math.min(
                                System.pollenRpmToTps(6000),
                                pollenShooterVelocity + System.pollenRpmToTps(25)
                        );
                    }
                }
                currentLT = gamepad2.left_trigger_pressed;
                if (currentLT != lastLT) {
                    lastLT = currentLT;
                    if (!currentLT) {
                        pollenShooterVelocity = Math.max(
                                0.0,
                                pollenShooterVelocity - System.pollenRpmToTps(25)
                        );
                    }
                }

                nectarCurrentRT = gamepad1.right_trigger_pressed;
                if (nectarCurrentRT != nectarLastRT) {
                    nectarLastRT = nectarCurrentRT;
                    if (!nectarCurrentRT) {
                        nectarShooterVelocity = Math.min(
                                System.nectarRpmToTps(6000),
                                nectarShooterVelocity + System.nectarRpmToTps(25)
                        );
                    }
                }
                nectarCurrentLT = gamepad1.left_trigger_pressed;
                if (nectarCurrentLT != nectarLastLT) {
                    nectarLastLT = nectarCurrentLT;
                    if (!nectarCurrentLT) {
                        nectarShooterVelocity = Math.max(
                                0.0,
                                nectarShooterVelocity - System.nectarRpmToTps(25)
                        );
                    }
                }

                double actualPollenTps = robot.pollenShooter.getVelocity();
                double actualNectarTps = robot.nectarShooter.getVelocity();
                double pollenShooterPower = shootersEnabled
                        ? calculateShooterPower(
                                pollenShooterVelocity,
                                actualPollenTps,
                                POLLEN_KS,
                                POLLEN_KV,
                                POLLEN_KP,
                                voltage
                        ) : 0.0;
                double nectarShooterPower = shootersEnabled
                        ? calculateShooterPower(
                                nectarShooterVelocity,
                                actualNectarTps,
                                NECTAR_KS,
                                NECTAR_KV,
                                NECTAR_KP,
                                voltage
                        ) : 0.0;
                robot.pollenShooter.setPower(pollenShooterPower);
                robot.nectarShooter.setPower(nectarShooterPower);

                telemetry.addData("TARGET PAIR VISIBLE", targetPairVisible ? "YES" : "NO");
                telemetry.addData("Target side", "%s (pipeline %d)",
                        targetBackSide ? "BACK" : "AUDIENCE", activePipeline);
                telemetry.addData("Tag " + activeLeftTagId,
                        Double.isFinite(leftTagTxDegrees)
                                ? String.format("tx %.2f deg", leftTagTxDegrees)
                                : "NOT SEEN");
                telemetry.addData("Tag " + activeRightTagId,
                        Double.isFinite(rightTagTxDegrees)
                                ? String.format("tx %.2f deg", rightTagTxDegrees)
                                : "NOT SEEN");
                telemetry.addData("Average target tx", targetPairVisible
                        ? String.format("%.2f deg", averageTxDegrees)
                        : "UNAVAILABLE");
                telemetry.addData("Robot target lock", robotLockHeld
                        ? (targetLocked ? "LOCKED" : "ALIGNING/NO TARGET")
                        : "RELEASED");
                telemetry.addData("Robot aim turn", "%.3f", robotAimTurnPower);
                telemetry.addData("Pollen position hold", pollenHoldZeroed
                        && pollenEncoderValid ? "ACTIVE" : "DISABLED");
                telemetry.addData("Pollen hold", "angle %.1f deg, error %.1f, power %.3f",
                        Math.toDegrees(currentPollenTurretAngle),
                        Math.toDegrees(pollenHoldError),
                        pollenHoldPower);

                telemetry.addData("Flywheels", shootersEnabled ? "ON" : "OFF");
                telemetry.addData("Feed sequence", isFeedSequenceActive
                        ? String.format("%.2f / %.2f s",
                                feedSequenceTime,
                                SHOOT_SEQUENCE_END_SECONDS)
                        : "IDLE");
                telemetry.addData("Intake / transfer", "%.2f / %.2f",
                        intakePower, transferPower);
                telemetry.addData("Pollen shooter", "target %.0f, actual %.0f TPS, pwr %.3f",
                        pollenShooterVelocity, actualPollenTps, pollenShooterPower);
                telemetry.addData("Nectar shooter", "target %.0f, actual %.0f TPS, pwr %.3f",
                        nectarShooterVelocity, actualNectarTps, nectarShooterPower);
                telemetry.addData("Pollen angle", "%.3f", commandedPollenAngle);
                telemetry.addData("Nectar angle", "%.3f", nectarAnglePosition);
                telemetry.addData("Pedro pose", "x %.1f, y %.1f, h %.1f deg",
                        robotPose.x(), robotPose.y(), Math.toDegrees(robotPose.heading()));
                telemetry.update();
            }
        } finally {
            limelight.stop();
            robot.stopDrive();
            robot.stopCollect();
            robot.pollenShooter.setPower(0.0);
            robot.nectarShooter.setPower(0.0);
            robot.pollenTurret.setPower(0.0);
            closeBothGates();
        }
    }

    private void openBothGates() {
        robot.setPollenGate(POLLEN_GATE_OPEN_POSITION);
        robot.setNectarGate(NECTAR_GATE_OPEN_POSITION);
        isPollenGateClosed = false;
        isNectarGateClosed = false;
    }

    private void closeBothGates() {
        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
        isPollenGateClosed = true;
        isNectarGateClosed = true;
    }

    private static final class TurretEncoderTracker {
        private double previousPhase;
        private int wrapCount;
        private double continuousServoTurns;
        private double zeroServoTurns;
        private double referenceAngleRad;
        private final double encoderSign;
        private final double minimumVoltage;
        private final double maximumVoltage;

        TurretEncoderTracker(
                double initialVoltage,
                double encoderSign,
                double minimumVoltage,
                double maximumVoltage
        ) {
            previousPhase = voltageToPhase(
                    initialVoltage,
                    minimumVoltage,
                    maximumVoltage
            );
            continuousServoTurns = previousPhase;
            zeroServoTurns = continuousServoTurns;
            referenceAngleRad = 0.0;
            this.encoderSign = encoderSign;
            this.minimumVoltage = minimumVoltage;
            this.maximumVoltage = maximumVoltage;
        }

        void update(double voltage) {
            double phase = voltageToPhase(voltage, minimumVoltage, maximumVoltage);
            double phaseChange = phase - previousPhase;
            if (phaseChange < -0.5) {
                wrapCount++;
            } else if (phaseChange > 0.5) {
                wrapCount--;
            }
            continuousServoTurns = wrapCount + phase;
            previousPhase = phase;
        }

        void setCurrentAngle(double angleRad) {
            zeroServoTurns = continuousServoTurns;
            referenceAngleRad = angleRad;
        }

        double getTurretAngle() {
            return referenceAngleRad
                    + encoderSign
                    * (continuousServoTurns - zeroServoTurns)
                    * 2.0
                    * Math.PI
                    / SERVO_TURNS_PER_TURRET_TURN;
        }
    }

    private static double voltageToPhase(
            double voltage,
            double minimumVoltage,
            double maximumVoltage
    ) {
        double voltageSpan = maximumVoltage - minimumVoltage;
        if (!Double.isFinite(voltage) || voltageSpan <= 0.0) {
            return 0.0;
        }
        return Range.clip(
                (voltage - minimumVoltage) / voltageSpan,
                0.0,
                1.0
        );
    }

    private static boolean isEncoderVoltageValid(
            double voltage,
            double minimumVoltage,
            double maximumVoltage
    ) {
        return Double.isFinite(voltage)
                && voltage >= minimumVoltage - ENCODER_VALID_MARGIN_VOLTAGE
                && voltage <= maximumVoltage + ENCODER_VALID_MARGIN_VOLTAGE
                && maximumVoltage > minimumVoltage;
    }

    private static double calculateShooterPower(
            double targetTps,
            double actualTps,
            double kS,
            double kV,
            double kP,
            double voltage
    ) {
        if (targetTps <= 0.0) {
            return 0.0;
        }
        double power = kS * Math.signum(targetTps)
                + kV * targetTps
                + kP * (targetTps - actualTps);
        if (voltage > 0.0 && Double.isFinite(voltage)) {
            power *= 12.0 / voltage;
        }
        return Range.clip(power, 0.0, 1.0);
    }
}
