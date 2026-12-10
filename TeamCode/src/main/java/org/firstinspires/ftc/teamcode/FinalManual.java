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

@TeleOp(name = "FinalManual", group = "Main")
public class FinalManual extends LinearOpMode {
    private static final boolean ROBOT_TARGET_LOCK_ENABLED = true;
    private static final boolean HOLD_NECTAR_TURRET_FORWARD = true;

    private static final double POLLEN_KS = 0.1;
    private static final double POLLEN_KV = 0.00064;
    private static final double POLLEN_KP = 0.012;
    private static final double NECTAR_KS = 0.1;
    private static final double NECTAR_KV = 0.00064;
    private static final double NECTAR_KP = 0.012;
    private static final double POLLEN_ANGLE_STEP = 0.01;
    private static final double NECTAR_ANGLE_STEP = 0.01;
    private static final double CLOSE_SHOT_Y_THRESHOLD_IN = 16.5;
    private static final double CLOSE_SHOT_ANGLE_POSITION = 0.05;
    private static final double SHOOT_WARMUP_SECONDS = 1.5;
    private static final double SHOOT_FEED_SECONDS = 3.0;
    private static final double SHOOT_SEQUENCE_END_SECONDS =
            SHOOT_WARMUP_SECONDS + SHOOT_FEED_SECONDS;
    private static final double SHOOT_INTAKE_POWER = 0.9;
    private static final double POLLEN_GATE_OPEN_POSITION = 0.45;
    private static final double POLLEN_GATE_CLOSED_POSITION = 1.0;
    private static final double NECTAR_GATE_OPEN_POSITION = 0;
    private static final double NECTAR_GATE_CLOSED_POSITION = 1.0;

    private static final String POLLEN_TURRET_ENCODER_NAME = "pollenturretencoder";
    private static final String NECTAR_TURRET_ENCODER_NAME = "nectarturretencoder";
    private static final String LIMELIGHT_NAME = "limelight";
    private static final int AUDIENCE_PIPELINE = 0;
    private static final int BACK_PIPELINE = 1;
    private static final int AUDIENCE_LEFT_TAG_ID = 39;
    private static final int AUDIENCE_RIGHT_TAG_ID = 40;
    private static final int BACK_LEFT_TAG_ID = 43;
    private static final int BACK_RIGHT_TAG_ID = 44;
    private static final long MAX_VISION_STALENESS_MS = 250;

    private static final double POLLEN_TRACKING_KP = 0.5;
    private static final double POLLEN_TRACKING_KI = 0.0;
    private static final double POLLEN_TRACKING_KD = 0.0002;
    private static final double POLLEN_TRACKING_MAX_POWER = 0.40;
    private static final double POLLEN_TRACKING_MIN_POWER = 0.04;
    private static final double POLLEN_TRACKING_DEADBAND_DEG = 0.5;
    private static final double POLLEN_TRACKING_DIRECTION = -1.0;
    private static final double POLLEN_POWER_TO_ANGLE_SIGN = 1.0;
    private static final double POLLEN_TURRET_RIGHT_SIGN = 1.0;
    private static final double ROBOT_AIM_KP = 0.012;
    private static final double MAX_ROBOT_AIM_TURN = 0.60;
    private static final double ROBOT_AIM_TOLERANCE_DEG = 1;

    // Pedro pose is measured at the robot's rotational center.
    private static final double START_X_IN = 8.2638;
    private static final double START_Y_IN = 7.95276;
    private static final double START_HEADING_RAD = 0.0;

    private static final double POLLEN_ENCODER_MIN_VOLTAGE = 0.0;
    private static final double POLLEN_ENCODER_MAX_VOLTAGE = 3.244;
    private static final double NECTAR_ENCODER_MIN_VOLTAGE = 0.0;
    private static final double NECTAR_ENCODER_MAX_VOLTAGE = 3.257;
    private static final double ENCODER_VALID_MARGIN_VOLTAGE = 0.05;
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.75;

    private static final double POLLEN_TURRET_ENCODER_SIGN = 1.0;
    private static final double NECTAR_TURRET_ENCODER_SIGN = 1.0;
    private static final double POLLEN_TURRET_POWER_SIGN = 1.0;
    private static final double NECTAR_TURRET_POWER_SIGN = 1.0;

    private static final double TURRET_KP = 0.85;
    private static final double TURRET_KD = 0.00;
    private static final double TURRET_KS = 0.04;
    private static final double MAX_AUTO_AIM_POWER = 1.0;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double STARTUP_TURRET_KP = 0.45;
    private static final double STARTUP_TURRET_KD = 0.0;
    private static final double STARTUP_MAX_TURRET_POWER = 0.50;

    // Turret angles are positive counterclockwise, so 90 degrees clockwise is -90.
    private static final double POLLEN_INIT_ANGLE_RAD = Math.toRadians(-45.0);
    private static final double POLLEN_START_ANGLE_RAD = 0.0;
    private static final double NECTAR_INIT_ANGLE_RAD = 0.0;
    private static final double NECTAR_START_ANGLE_RAD = 0.0;
    // Pollen travel: 90 degrees clockwise -> forward -> 75 degrees counterclockwise.
    private static final double POLLEN_MIN_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double POLLEN_MAX_ANGLE_RAD = Math.toRadians(75.0);
    private static final double POLLEN_LIMIT_MARGIN_RAD = Math.toRadians(5.0);
    // Allowed physical arc is 270 -> 0 -> 70 degrees, never through 180.
    // Nectar encoder 0 degrees is physical robot-forward (0 degrees).
    private static final double NECTAR_MIN_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double NECTAR_MAX_ANGLE_RAD = Math.toRadians(70.0);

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
    private boolean previousShootButton = false;
    private boolean isFeedSequenceActive = false;
    private boolean previousFeedSequenceButton = false;
    private boolean isNectarGateClosed = false;
    private boolean nectarCurrentB = true;
    private boolean nectarLastB = true;
    private boolean nectarLastRT = true;
    private boolean nectarCurrentRT = true;
    private boolean nectarLastLT = true;
    private boolean nectarCurrentLT = true;
    private boolean previousAngleUp = false;
    private boolean previousAngleDown = false;
    private boolean previousNectarAngleUp = false;
    private boolean previousNectarAngleDown = false;

    private double shooterVelocity = System.pollenRpmToTps(1400);
    private double nectarShooterVelocity = System.nectarRpmToTps(1400);
    private double collectionPower = 1;
    private double pollenAnglePosition = 0.0;
    private double nectarAnglePosition = 0.0;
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
        AnalogInput nectarTurretEncoder = hardwareMap.get(
                AnalogInput.class,
                NECTAR_TURRET_ENCODER_NAME
        );
        Limelight3A limelight = hardwareMap.get(
                Limelight3A.class,
                LIMELIGHT_NAME
        );
        limelight.pipelineSwitch(AUDIENCE_PIPELINE);
        limelight.start();

        PinpointLocalizer localizer = new PinpointLocalizer(
                hardwareMap,
                Constants.localizerConfig
        );
        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));

        double pollenEncoderVoltage = pollenTurretEncoder.getVoltage();
        double nectarEncoderVoltage = nectarTurretEncoder.getVoltage();
        TurretEncoderTracker pollenTurretTracker = new TurretEncoderTracker(
                pollenEncoderVoltage,
                POLLEN_TURRET_ENCODER_SIGN,
                POLLEN_ENCODER_MIN_VOLTAGE,
                POLLEN_ENCODER_MAX_VOLTAGE
        );
        TurretEncoderTracker nectarTurretTracker = new TurretEncoderTracker(
                nectarEncoderVoltage,
                NECTAR_TURRET_ENCODER_SIGN,
                NECTAR_ENCODER_MIN_VOLTAGE,
                NECTAR_ENCODER_MAX_VOLTAGE
        );
        boolean pollenTurretZeroed = isEncoderVoltageValid(
                pollenEncoderVoltage,
                POLLEN_ENCODER_MIN_VOLTAGE,
                POLLEN_ENCODER_MAX_VOLTAGE
        );
        boolean nectarTurretZeroed = isEncoderVoltageValid(
                nectarEncoderVoltage,
                NECTAR_ENCODER_MIN_VOLTAGE,
                NECTAR_ENCODER_MAX_VOLTAGE
        );
        boolean previousInitZeroButton = false;
        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);

        // INIT keeps both turret powers at zero. The hand-positioned pollen
        // turret is treated as -90 degrees (90 clockwise), while the
        // forward-facing nectar turret is treated as 0 degrees.
        while (!isStarted() && !isStopRequested()) {
            pollenEncoderVoltage = pollenTurretEncoder.getVoltage();
            nectarEncoderVoltage = nectarTurretEncoder.getVoltage();
            boolean pollenEncoderValid = isEncoderVoltageValid(
                    pollenEncoderVoltage,
                    POLLEN_ENCODER_MIN_VOLTAGE,
                    POLLEN_ENCODER_MAX_VOLTAGE
            );
            boolean nectarEncoderValid = isEncoderVoltageValid(
                    nectarEncoderVoltage,
                    NECTAR_ENCODER_MIN_VOLTAGE,
                    NECTAR_ENCODER_MAX_VOLTAGE
            );
            if (pollenEncoderValid) {
                pollenTurretTracker.update(pollenEncoderVoltage);
                pollenTurretTracker.setCurrentAngle(POLLEN_INIT_ANGLE_RAD);
                pollenTurretZeroed = true;
            }
            if (nectarEncoderValid) {
                nectarTurretTracker.update(nectarEncoderVoltage);
                nectarTurretTracker.setCurrentAngle(NECTAR_INIT_ANGLE_RAD);
                nectarTurretZeroed = true;
            }

            boolean initZeroButton = gamepad1.a;
            if (initZeroButton && !previousInitZeroButton) {
                if (pollenEncoderValid) {
                    pollenTurretTracker.setCurrentAngle(POLLEN_INIT_ANGLE_RAD);
                    pollenTurretZeroed = true;
                }
                if (nectarEncoderValid) {
                    nectarTurretTracker.setCurrentAngle(NECTAR_INIT_ANGLE_RAD);
                    nectarTurretZeroed = true;
                }
            }
            previousInitZeroButton = initZeroButton;

            telemetry.addData("Pollen turret angle", "%.1f deg",
                    Math.toDegrees(pollenTurretTracker.getTurretAngle()));
            telemetry.addData("Nectar turret angle", "%.1f deg",
                    Math.toDegrees(nectarTurretTracker.getTurretAngle()));
            telemetry.addLine("INIT placement: pollen 90 deg CW, nectar forward");
            telemetry.addLine("G1 RB: hold for robot target lock");
            telemetry.update();
            idle();
        }

        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        // Before enabling driver controls or vision aiming, rotate the pollen
        // turret from 90 degrees clockwise (-90) to the robot-forward
        // 0-degree position. The nectar/Limelight turret remains forward at 0.
        ElapsedTime startupTurretLoopTimer = new ElapsedTime();
        double previousStartupPollenAngle = pollenTurretTracker.getTurretAngle();
        boolean pollenAtStartAngle = false;
        while (opModeIsActive()) {
            pollenEncoderVoltage = pollenTurretEncoder.getVoltage();
            boolean pollenEncoderValid = isEncoderVoltageValid(
                    pollenEncoderVoltage,
                    POLLEN_ENCODER_MIN_VOLTAGE,
                    POLLEN_ENCODER_MAX_VOLTAGE
            );
            if (!pollenEncoderValid || !pollenTurretZeroed) {
                break;
            }

            pollenTurretTracker.update(pollenEncoderVoltage);
            double currentPollenAngle = pollenTurretTracker.getTurretAngle();
            double pollenStartError = POLLEN_START_ANGLE_RAD - currentPollenAngle;
            if (Math.abs(pollenStartError) <= AIM_TOLERANCE_RAD) {
                pollenAtStartAngle = true;
                break;
            }

            double deltaTime = Math.max(startupTurretLoopTimer.seconds(), 0.001);
            startupTurretLoopTimer.reset();
            double pollenVelocity = (currentPollenAngle - previousStartupPollenAngle)
                    / deltaTime;
            previousStartupPollenAngle = currentPollenAngle;
            double pollenStartupPower = STARTUP_TURRET_KP * pollenStartError
                    - STARTUP_TURRET_KD * pollenVelocity
                    + Math.copySign(TURRET_KS, pollenStartError);
            pollenStartupPower = Range.clip(
                    pollenStartupPower,
                    -STARTUP_MAX_TURRET_POWER,
                    STARTUP_MAX_TURRET_POWER
            );
            pollenStartupPower = applyTurretLimits(
                    pollenStartupPower,
                    currentPollenAngle,
                    POLLEN_MIN_ANGLE_RAD,
                    POLLEN_MAX_ANGLE_RAD
            );

            robot.pollenTurret.setPower(
                    POLLEN_TURRET_POWER_SIGN * pollenStartupPower
            );
            robot.nectarTurret.setPower(0.0);
            telemetry.addLine("Positioning pollen turret before controls start");
            telemetry.addData("Pollen turret", "%.1f / 0.0 deg",
                    Math.toDegrees(currentPollenAngle));
            telemetry.addData("Startup turret power", "%.3f",
                    pollenStartupPower);
            telemetry.update();
            idle();
        }
        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);

        boolean startupPositionFailed = !pollenAtStartAngle;
        if (startupPositionFailed) {
            telemetry.addLine("WARNING: pollen startup ended before reaching 0 deg");
            telemetry.addLine("Check the turret encoder or Stop request");
            telemetry.update();
        }

        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));
        robot.setFlower(1);
        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
        isPollenGateClosed = true;
        isNectarGateClosed = true;
        robot.setPollenAngle(pollenAnglePosition);
        robot.setNectarAngle(nectarAnglePosition);
        robot.imuResetYaw();
        isFlowerUp = robot.flowerR.getPosition() > 0.75;

        ElapsedTime intakeTimer = new ElapsedTime();
        ElapsedTime shootingTimer = new ElapsedTime();
        ElapsedTime turretLoopTimer = new ElapsedTime();
        double previousNectarTurretAngle = nectarTurretTracker.getTurretAngle();
        boolean targetBackSide = false;
        boolean previousTargetButton = false;
        double pollenTrackingIntegral = 0.0;
        double previousTrackingTxDegrees = 0.0;
        boolean hadTrackingTarget = false;

        try {
            while (opModeIsActive()) {
                voltage = robot.getBatteryVoltage(hardwareMap);
                localizer.update();
                Pose robotPose = localizer.pose();

                pollenEncoderVoltage = pollenTurretEncoder.getVoltage();
                nectarEncoderVoltage = nectarTurretEncoder.getVoltage();
                boolean pollenEncoderValid = isEncoderVoltageValid(
                        pollenEncoderVoltage,
                        POLLEN_ENCODER_MIN_VOLTAGE,
                        POLLEN_ENCODER_MAX_VOLTAGE
                );
                boolean nectarEncoderValid = isEncoderVoltageValid(
                        nectarEncoderVoltage,
                        NECTAR_ENCODER_MIN_VOLTAGE,
                        NECTAR_ENCODER_MAX_VOLTAGE
                );
                if (pollenEncoderValid) {
                    pollenTurretTracker.update(pollenEncoderVoltage);
                }
                if (nectarEncoderValid) {
                    nectarTurretTracker.update(nectarEncoderVoltage);
                }

                double currentPollenTurretAngle = pollenTurretTracker.getTurretAngle();
                double currentNectarTurretAngle = nectarTurretTracker.getTurretAngle();
                double deltaTime = Math.max(turretLoopTimer.seconds(), 0.001);
                turretLoopTimer.reset();
                double nectarTurretVelocity = (currentNectarTurretAngle
                        - previousNectarTurretAngle)
                        / deltaTime;
                previousNectarTurretAngle = currentNectarTurretAngle;

                double poseHeading = robotPose.heading();
                boolean poseValid = Double.isFinite(robotPose.x())
                        && Double.isFinite(robotPose.y())
                        && Double.isFinite(poseHeading);

                boolean targetButton = gamepad2.y;
                if (targetButton && !previousTargetButton) {
                    targetBackSide = !targetBackSide;
                    limelight.pipelineSwitch(
                            targetBackSide ? BACK_PIPELINE : AUDIENCE_PIPELINE
                    );
                    pollenTrackingIntegral = 0.0;
                    previousTrackingTxDegrees = 0.0;
                    hadTrackingTarget = false;
                }
                previousTargetButton = targetButton;
                int activePipeline = targetBackSide
                        ? BACK_PIPELINE
                        : AUDIENCE_PIPELINE;
                int activeLeftTagId = targetBackSide
                        ? BACK_LEFT_TAG_ID
                        : AUDIENCE_LEFT_TAG_ID;
                int activeRightTagId = targetBackSide
                        ? BACK_RIGHT_TAG_ID
                        : AUDIENCE_RIGHT_TAG_ID;

                LLResult visionResult = limelight.getLatestResult();
                boolean visionResultValid = visionResult != null
                        && visionResult.isValid()
                        && visionResult.getPipelineIndex() == activePipeline
                        && visionResult.getStaleness() <= MAX_VISION_STALENESS_MS;

                LLResultTypes.FiducialResult leftCentralTag = null;
                LLResultTypes.FiducialResult rightCentralTag = null;
                if (visionResultValid) {
                    for (LLResultTypes.FiducialResult fiducial
                            : visionResult.getFiducialResults()) {
                        if (fiducial.getFiducialId() == activeLeftTagId) {
                            leftCentralTag = fiducial;
                        } else if (fiducial.getFiducialId() == activeRightTagId) {
                            rightCentralTag = fiducial;
                        }
                    }
                }

                boolean visionTargetValid = leftCentralTag != null
                        && rightCentralTag != null;
                double leftCentralTagTxDegrees = leftCentralTag != null
                        ? leftCentralTag.getTargetXDegrees()
                        : Double.NaN;
                double rightCentralTagTxDegrees = rightCentralTag != null
                        ? rightCentralTag.getTargetXDegrees()
                        : Double.NaN;
                double trackingTxDegrees = visionTargetValid
                        ? (leftCentralTagTxDegrees + rightCentralTagTxDegrees) / 2.0
                        : 0.0;
                double trackedTagArea = visionTargetValid
                        ? (leftCentralTag.getTargetArea()
                                + rightCentralTag.getTargetArea()) / 2.0
                        : 0.0;

                double pollenTrackingDerivative = 0.0;
                double pollenTrackingPidOutput = 0.0;
                double pollenReturnErrorRad = POLLEN_START_ANGLE_RAD
                        - currentPollenTurretAngle;
                double pollenTurretPower = 0.0;
                if (visionTargetValid && pollenEncoderValid && pollenTurretZeroed) {
                    if (!hadTrackingTarget) {
                        previousTrackingTxDegrees = trackingTxDegrees;
                        pollenTrackingIntegral = 0.0;
                    }

                    pollenTrackingDerivative = (trackingTxDegrees
                            - previousTrackingTxDegrees) / deltaTime;
                    pollenTrackingIntegral += trackingTxDegrees * deltaTime;
                    pollenTrackingIntegral = Range.clip(
                            pollenTrackingIntegral,
                            -50.0,
                            50.0
                    );
                    pollenTrackingPidOutput = POLLEN_TRACKING_KP * trackingTxDegrees
                            + POLLEN_TRACKING_KI * pollenTrackingIntegral
                            + POLLEN_TRACKING_KD * pollenTrackingDerivative;
                    pollenTurretPower = Range.clip(
                            pollenTrackingPidOutput * POLLEN_TRACKING_DIRECTION,
                            -POLLEN_TRACKING_MAX_POWER,
                            POLLEN_TRACKING_MAX_POWER
                    );

                    if (Math.abs(trackingTxDegrees)
                            <= POLLEN_TRACKING_DEADBAND_DEG) {
                        pollenTurretPower = 0.0;
                        pollenTrackingIntegral = 0.0;
                    } else if (Math.abs(pollenTurretPower)
                            < POLLEN_TRACKING_MIN_POWER) {
                        pollenTurretPower = Math.copySign(
                                POLLEN_TRACKING_MIN_POWER,
                                pollenTurretPower
                        );
                    }

                    previousTrackingTxDegrees = trackingTxDegrees;
                    hadTrackingTarget = true;
                } else {
                    pollenTrackingIntegral = 0.0;
                    previousTrackingTxDegrees = 0.0;
                    hadTrackingTarget = false;

                    // When vision has no usable AprilTag, bring the turret back
                    // to its encoder-calibrated forward position instead of
                    // leaving it at the last tracked angle.
                    if (pollenEncoderValid
                            && pollenTurretZeroed
                            && Math.abs(pollenReturnErrorRad) > AIM_TOLERANCE_RAD) {
                        double pollenReturnAnglePower = TURRET_KP
                                * pollenReturnErrorRad
                                + Math.copySign(TURRET_KS, pollenReturnErrorRad);
                        pollenTurretPower = Range.clip(
                                pollenReturnAnglePower / POLLEN_POWER_TO_ANGLE_SIGN,
                                -POLLEN_TRACKING_MAX_POWER,
                                POLLEN_TRACKING_MAX_POWER
                        );
                    }
                }

                double pollenAngleDirection = pollenTurretPower
                        * POLLEN_POWER_TO_ANGLE_SIGN;
                double pollenSoftMinimum = POLLEN_MIN_ANGLE_RAD
                        + POLLEN_LIMIT_MARGIN_RAD;
                double pollenSoftMaximum = POLLEN_MAX_ANGLE_RAD
                        - POLLEN_LIMIT_MARGIN_RAD;
                if ((currentPollenTurretAngle <= pollenSoftMinimum
                        && pollenAngleDirection < 0.0)
                        || (currentPollenTurretAngle >= pollenSoftMaximum
                        && pollenAngleDirection > 0.0)) {
                    pollenTurretPower = 0.0;
                }

                double targetNectarTurretAngle = HOLD_NECTAR_TURRET_FORWARD
                        ? NECTAR_START_ANGLE_RAD
                        : currentNectarTurretAngle;
                double nectarTurretError = targetNectarTurretAngle
                        - currentNectarTurretAngle;
                double nectarTurretPower = 0.0;

                if (nectarEncoderValid && nectarTurretZeroed) {
                    if (HOLD_NECTAR_TURRET_FORWARD) {
                        if (Math.abs(nectarTurretError) > AIM_TOLERANCE_RAD) {
                            nectarTurretPower = TURRET_KP * nectarTurretError
                                    - TURRET_KD * nectarTurretVelocity
                                    + Math.copySign(TURRET_KS, nectarTurretError);
                            nectarTurretPower = Range.clip(
                                    nectarTurretPower,
                                    -MAX_AUTO_AIM_POWER,
                                    MAX_AUTO_AIM_POWER
                            );
                        }
                    }
                    nectarTurretPower = applyTurretLimits(
                            nectarTurretPower,
                            currentNectarTurretAngle,
                            NECTAR_MIN_ANGLE_RAD,
                            NECTAR_MAX_ANGLE_RAD
                    );
                }

                robot.pollenTurret.setPower(
                        POLLEN_TURRET_POWER_SIGN * pollenTurretPower
                );
                robot.nectarTurret.setPower(
                        NECTAR_TURRET_POWER_SIGN * nectarTurretPower
                );

                if (gamepad1.left_bumper) {
                    robot.imuResetYaw();
                }

                boolean robotAimTargetValid = pollenEncoderValid
                        && pollenTurretZeroed
                        && visionTargetValid;
                double targetBearingDegrees = Math.IEEEremainder(
                        POLLEN_TURRET_RIGHT_SIGN
                                * Math.toDegrees(currentPollenTurretAngle)
                                + trackingTxDegrees,
                        360.0
                );
                boolean targetLocked = robotAimTargetValid
                        && Math.abs(targetBearingDegrees)
                        <= ROBOT_AIM_TOLERANCE_DEG;
                boolean robotLockHeld = ROBOT_TARGET_LOCK_ENABLED
                        && gamepad1.right_bumper;
                double robotAimTurnPower = 0.0;
                if (robotLockHeld && robotAimTargetValid && !targetLocked) {
                    robotAimTurnPower = Range.clip(
                            ROBOT_AIM_KP * targetBearingDegrees,
                            -MAX_ROBOT_AIM_TURN,
                            MAX_ROBOT_AIM_TURN
                    );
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
                    isShooting = !isShooting;
                }
                previousShootButton = shootButton;

                boolean feedSequenceStoppedThisLoop = false;
                boolean feedSequenceButton = gamepad1.y;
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
                    } else {
                        // Keep both shooter gates open for the active sequence.
                        // Feed starts only after the flywheel warmup.
                        robot.setPollenGate(POLLEN_GATE_OPEN_POSITION);
                        robot.setNectarGate(NECTAR_GATE_OPEN_POSITION);
                        isPollenGateClosed = false;
                        isNectarGateClosed = false;
                        if (shootingElapsedTime >= SHOOT_WARMUP_SECONDS) {
                            shootingCollectionPower = SHOOT_INTAKE_POWER;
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
                    intakePower = shootingCollectionPower;
                    transferPower = shootingCollectionPower;
                } else {
                    intakePower = isCounting
                            ? -0.5
                            : (collecting ? collectionPower : 0.0);
                    transferPower = isCounting
                            ? -0.5
                            : (collecting ? collectionPower : 0.0);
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
                        && currentB != lastB) {
                    if (!currentB) {
                        robot.setPollenGate(isPollenGateClosed
                                ? POLLEN_GATE_OPEN_POSITION
                                : POLLEN_GATE_CLOSED_POSITION);
                        isPollenGateClosed = !isPollenGateClosed;
                    }
                }
                lastB = currentB;

                nectarCurrentB = gamepad1.b;
                if (!isFeedSequenceActive
                        && !feedSequenceStoppedThisLoop
                        && nectarCurrentB != nectarLastB) {
                    if (!nectarCurrentB) {
                        robot.setNectarGate(isNectarGateClosed
                                ? NECTAR_GATE_OPEN_POSITION
                                : NECTAR_GATE_CLOSED_POSITION);
                        isNectarGateClosed = !isNectarGateClosed;
                    }
                }
                nectarLastB = nectarCurrentB;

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

                if (isShooting) {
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

                    nectarShooterPower = Range.clip(nectarShooterPower, 0.0, 1.0);
                    robot.nectarShooter.setPower(nectarShooterPower);
                } else {
                    robot.nectarShooter.setPower(0.0);
                }

                boolean pollenTurretAimed = pollenEncoderValid
                        && pollenTurretZeroed
                        && visionTargetValid
                        && Math.abs(trackingTxDegrees)
                        <= POLLEN_TRACKING_DEADBAND_DEG;
                boolean nectarTurretAimed = nectarEncoderValid
                        && nectarTurretZeroed
                        && Math.abs(nectarTurretError) <= AIM_TOLERANCE_RAD;
                boolean aimed = pollenTurretAimed && nectarTurretAimed;
                String pollenTrackingMode;
                if (!pollenEncoderValid || !pollenTurretZeroed) {
                    pollenTrackingMode = "ENCODER INVALID";
                } else if (visionTargetValid) {
                    pollenTrackingMode = pollenTurretAimed ? "AIMED" : "TRACKING";
                } else if (Math.abs(pollenReturnErrorRad) <= AIM_TOLERANCE_RAD) {
                    pollenTrackingMode = "ZERO - NO TARGET";
                } else {
                    pollenTrackingMode = "RETURNING TO ZERO";
                }

                telemetry.addData(
                        "Pollen Gate",
                        robot.pollenGate.getPosition() >= 0.75 ? "Close" : "Open"
                );
                telemetry.addData("Pollen Angle", "command %.3f, servo %.3f",
                        commandedPollenAngle, robot.pollenAngle.getPosition());
                telemetry.addData("Pollen Angle Manual", "%.3f (0 steep, 1 shallow)",
                        pollenAnglePosition);
                telemetry.addData(
                        "Nectar Gate",
                        robot.nectarGate.getPosition() >= 0.75 ? "Close" : "Open"
                );
                telemetry.addData("Nectar Angle", "command %.3f, servo %.3f",
                        nectarAnglePosition, robot.nectarAngle.getPosition());
                telemetry.addData("Robot-center Y", "%.1f in%s",
                        robotPose.y(),
                        closeShotAngleOverride ? " (angle forced to 0.05)" : "");
                telemetry.addData("Intake Power", "%.2f", intakePower);
                telemetry.addData("Transfer Power", "%.2f", transferPower);
                telemetry.addData("Flywheels", isShooting ? "ON" : "OFF");
                telemetry.addData("Feed sequence", isFeedSequenceActive
                        ? String.format("%.2f / %.2f s",
                                shootingElapsedTime,
                                SHOOT_SEQUENCE_END_SECONDS)
                        : "IDLE");
                telemetry.addData("Flower", isFlowerUp ? "Up" : "Down");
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
                telemetry.addData("Battery", "%.2f V (x%.3f)",
                        voltage, voltageCompensation);

                telemetry.addData("Pedro pose", "x %.1f, y %.1f, h %.1f deg",
                        robotPose.x(), robotPose.y(), Math.toDegrees(poseHeading));
                telemetry.addData("Startup position",
                        startupPositionFailed ? "FAILED - CONTINUING" : "READY");
                telemetry.addData("Limelight target", "%s (pipeline %d)",
                        targetBackSide ? "BACK" : "AUDIENCE", activePipeline);
                telemetry.addData("Limelight connected", limelight.isConnected());
                telemetry.addData("Limelight result",
                        visionResultValid ? "VALID" : "MISSING/STALE");
                telemetry.addData("Central tag " + activeLeftTagId,
                        leftCentralTag != null
                                ? String.format("%.2f deg", leftCentralTagTxDegrees)
                                : "NOT SEEN");
                telemetry.addData("Central tag " + activeRightTagId,
                        rightCentralTag != null
                                ? String.format("%.2f deg", rightCentralTagTxDegrees)
                                : "NOT SEEN");
                telemetry.addData("Central midpoint tx", visionTargetValid
                        ? String.format("%.2f deg", trackingTxDegrees)
                        : "NEED BOTH TAGS");
                telemetry.addData("Average central tag area", "%.2f%%", trackedTagArea);
                telemetry.addData("Pollen tracking mode", pollenTrackingMode);
                telemetry.addData("Robot target lock", robotLockHeld
                        ? (targetLocked ? "LOCKED" : "ALIGNING/NO TARGET")
                        : "RELEASED");
                telemetry.addData("Target bearing", "%.2f deg",
                        targetBearingDegrees);
                telemetry.addData("Robot aim turn", "%.3f", robotAimTurnPower);
                telemetry.addData("Nectar turret target", "%.1f deg (FORWARD HOLD)",
                        Math.toDegrees(targetNectarTurretAngle));
                telemetry.addData("Pollen turret encoder", "%.4f V, wrap %d",
                        pollenEncoderVoltage, pollenTurretTracker.getWrapCount());
                telemetry.addData("Pollen turret", "angle %.1f, tx %.1f, power %.3f",
                        Math.toDegrees(currentPollenTurretAngle),
                        trackingTxDegrees, pollenTurretPower);
                telemetry.addData("Pollen tracking PID", "P %.4f, I %.4f, D %.4f",
                        POLLEN_TRACKING_KP * trackingTxDegrees,
                        POLLEN_TRACKING_KI * pollenTrackingIntegral,
                        POLLEN_TRACKING_KD * pollenTrackingDerivative);
                telemetry.addData("Nectar turret encoder", "%.4f V, wrap %d",
                        nectarEncoderVoltage, nectarTurretTracker.getWrapCount());
                telemetry.addData("Nectar turret", "angle %.1f, error %.1f, power %.3f",
                        Math.toDegrees(currentNectarTurretAngle),
                        Math.toDegrees(nectarTurretError), nectarTurretPower);
                telemetry.addData("Pollen aimed / nectar forward", aimed);
                telemetry.update();
            }
        } finally {
            limelight.stop();
            robot.stopDrive();
            robot.stopCollect();
            robot.pollenShooter.setPower(0.0);
            robot.nectarShooter.setPower(0.0);
            robot.pollenTurret.setPower(0.0);
            robot.nectarTurret.setPower(0.0);
            robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
            robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
        }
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

        int getWrapCount() {
            return wrapCount;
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

    private static double applyTurretLimits(
            double power,
            double turretAngle,
            double minimumAngle,
            double maximumAngle
    ) {
        if ((turretAngle <= minimumAngle && power < 0.0)
                || (turretAngle >= maximumAngle && power > 0.0)) {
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



