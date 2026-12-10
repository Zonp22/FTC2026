package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoTestRed1", group = "Main")
public class AutoTestRed1 extends OpMode {
    private static final Pose START_POSE = new Pose(
            57.65171252661576,
            8.07221582710545,
            Math.toRadians(180.0)
    );
    private static final Pose COLLECTION_POSE = new Pose(
            11.8313,
            8.1921,
            Math.toRadians(180.0)
    );
    private static final Pose PATH_2_CONTROL_1 = new Pose(
            36.4454,
            46.4182,
            0.0
    );
    private static final Pose PATH_2_CONTROL_2 = new Pose(
            6.4223,
            118.1081,
            0.0
    );
    private static final Pose SECOND_SHOT_POSE = new Pose(
            55.0336,
            120.7188,
            Math.toRadians(270.0)
    );
    private static final Pose PATH_3_START_POSE = new Pose(
            55.0336,
            120.7188,
            0.0
    );
    private static final Pose FINAL_POSE = new Pose(
            7.2605,
            120.7255,
            0.0
    );

    private static final double SHOOTER_WARMUP_SECONDS = 5;
    private static final double SECOND_SHOT_AIM_TIMEOUT_SECONDS = 6.0;
    private static final double PATH_TIMEOUT_SECONDS = 8.0;
    private static final double PATH_3_TURN_TIMEOUT_SECONDS = 4.0;
    private static final double PATH_3_HEADING_TOLERANCE_RAD = Math.toRadians(3.0);
    private static final double FINAL_POSE_TOLERANCE_IN = 0.75;
    private static final double FINAL_HEADING_TOLERANCE_RAD = Math.toRadians(3.0);
    private static final double FINAL_POSE_SETTLE_TIMEOUT_SECONDS = 4.0;
    private static final double COLLECTION_POWER = 0.9;
    private static final double COLLECTION_DWELL_SECONDS = 2.0;

    private static final double NECTAR_TARGET_TPS = System.nectarRpmToTps(1400.0);
    private static final double POLLEN_KS = 0.11;
    private static final double POLLEN_KV = 0.00037;
    private static final double POLLEN_KP = 0.00660;
    private static final double NECTAR_KS = 0.035;
    private static final double NECTAR_KV = 0.00037;
    private static final double NECTAR_KP = 0.00350;
    private static final double POLLEN_RPM_PER_INCH = 10.62;
    private static final double POLLEN_RPM_INTERCEPT = 2513.48;
    private static final double POLLEN_RPM_STEP = 20.0;
    private static final double MIN_CALIBRATED_DISTANCE_IN = 29.65;
    private static final double MAX_CALIBRATED_DISTANCE_IN = 48.65;

    private static final double POLLEN_GATE_CLOSED_POSITION = 1.0;
    private static final double NECTAR_GATE_CLOSED_POSITION = 1.0;
    private static final double FLOWERS_UP_POSITION = 0.078888;

    private static final String TURRET_ENCODER_NAME = "pollenturretencoder";
    private static final double CELL_TARGET_X_IN = 57.69;
    private static final double AUDIENCE_CELL_Y_IN = 58.83;
    private static final double BACK_CELL_Y_IN = 84.68;
    private static final double TURRET_FORWARD_OFFSET_IN = -3.21374;
    private static final double TURRET_LEFT_OFFSET_IN = 0.0;
    private static final double ENCODER_MIN_VOLTAGE = 0.0;
    private static final double ENCODER_MAX_VOLTAGE = 3.236;
    private static final double ENCODER_VALID_MARGIN_VOLTAGE = 0.025;
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.73;
    private static final double TURRET_ENCODER_SIGN = 1.0;
    private static final double TURRET_POWER_SIGN = 1.0;
    private static final double TURRET_KP = 0.9;
    private static final double TURRET_KD = 0.0;
    private static final double TURRET_KS = 0.04;
    private static final double MAX_AUTO_AIM_POWER = 0.40;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double TURRET_ZERO_TIMEOUT_SECONDS = 4.0;
    private static final double INIT_TURRET_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double MIN_TURRET_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double MAX_TURRET_ANGLE_RAD = Math.toRadians(90.0);
    private static final double TURRET_LIMIT_MARGIN_RAD = Math.toRadians(5.0);
    private static final double SOFT_MIN_TURRET_ANGLE_RAD =
            MIN_TURRET_ANGLE_RAD + TURRET_LIMIT_MARGIN_RAD;
    private static final double SOFT_MAX_TURRET_ANGLE_RAD =
            MAX_TURRET_ANGLE_RAD - TURRET_LIMIT_MARGIN_RAD;

    private enum AutoState {
        FIRST_SHOT_WARMUP,
        FIRST_SHOT,
        COLLECTING,
        COLLECTION_DWELL,
        MOVING_TO_SECOND_SHOT,
        SECOND_SHOT_WARMUP,
        SECOND_SHOT,
        TURN_FOR_PATH_3,
        FINAL_PATH,
        FINAL_POSE_SETTLE,
        TURRET_TO_ZERO,
        DONE
    }

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime turretLoopTimer = new ElapsedTime();

    private System robot;
    private Follower follower;
    private ForesightConfig foresightConfig;
    private Mecanum drivetrain;
    private AnalogInput turretEncoder;
    private TurretEncoderTracker turretTracker;
    private Path collectionPath;
    private Path secondShotPath;
    private Path finalPath;
    private AutoState state = AutoState.DONE;
    private boolean flywheelsEnabled = false;
    private String stopReason = "";
    private double pollenPower = 0.0;
    private double nectarPower = 0.0;
    private double pollenTargetTps = System.pollenRpmToTps(3020.0);
    private double pollenGoalDistanceIn = Double.NaN;
    private double pollenRpmDistanceIn = Double.NaN;
    private boolean pollenDistanceClamped = false;
    private boolean turretZeroed = false;
    private boolean turretEncoderValid = false;
    private boolean turretTargetWithinLimits = false;
    private double turretEncoderVoltage = Double.NaN;
    private double previousTurretAngle = INIT_TURRET_ANGLE_RAD;
    private double currentTurretAngle = INIT_TURRET_ANGLE_RAD;
    private double requestedTurretAngle = INIT_TURRET_ANGLE_RAD;
    private double targetTurretAngle = INIT_TURRET_ANGLE_RAD;
    private double turretError = 0.0;
    private double turretPower = 0.0;
    private boolean targetBackCell = false;

    @Override
    public void init() {
        robot = new System();
        robot.motorSetup(hardwareMap, robot.motorConfigs);
        robot.servoSetup(hardwareMap, robot.servoConfigs);
        robot.setDirection(robot.motorReverses);
        robot.setEncoder(robot.motorEncodes);
        robot.pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);
        robot.cancelShootingSequence();
        setFlowersUp();

        turretEncoder = hardwareMap.get(AnalogInput.class, TURRET_ENCODER_NAME);
        turretEncoderVoltage = turretEncoder.getVoltage();
        turretTracker = new TurretEncoderTracker(turretEncoderVoltage);
        turretEncoderValid = isEncoderVoltageValid(turretEncoderVoltage);
        if (turretEncoderValid) {
            turretTracker.setCurrentAngle(INIT_TURRET_ANGLE_RAD);
            turretZeroed = true;
        }

        PinpointLocalizer localizer = new PinpointLocalizer(
                hardwareMap,
                Constants.localizerConfig
        );
        drivetrain = new Mecanum(
                hardwareMap,
                Constants.drivetrainConfig
        );
        foresightConfig = createForesightConfig();
        follower = new Follower(
                localizer,
                drivetrain,
                new Foresight(foresightConfig)
        );
        follower.setPose(START_POSE);

        collectionPath = line(START_POSE, COLLECTION_POSE)
                .linear(START_POSE, COLLECTION_POSE);
        secondShotPath = curve(
                COLLECTION_POSE,
                PATH_2_CONTROL_1,
                PATH_2_CONTROL_2,
                SECOND_SHOT_POSE
        ).linear(COLLECTION_POSE, SECOND_SHOT_POSE)
                .with(foresightConfig.maxPathSpeed.at(1.0));
        finalPath = line(PATH_3_START_POSE, FINAL_POSE)
                .linear(PATH_3_START_POSE, FINAL_POSE)
                .with(foresightConfig.maxPathSpeed.at(1.0));

        telemetry.addLine("AutoTestRed1 ready");
        telemetry.addLine("Start heading: 180 deg");
        telemetry.addLine("Place the pollen turret at -90 deg during INIT");
        telemetry.addLine("First shot: audience cell; second shot: back cell");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        setFlowersUp();
        turretEncoderVoltage = turretEncoder.getVoltage();
        turretEncoderValid = isEncoderVoltageValid(turretEncoderVoltage);
        if (turretEncoderValid) {
            turretTracker.update(turretEncoderVoltage);
            turretTracker.setCurrentAngle(INIT_TURRET_ANGLE_RAD);
            turretZeroed = true;
            currentTurretAngle = INIT_TURRET_ANGLE_RAD;
        }
        robot.pollenTurret.setPower(0.0);

        telemetry.addData("Turret reference", "%.1f deg",
                Math.toDegrees(currentTurretAngle));
        telemetry.addData("Turret encoder", "%.4f V (%s)",
                turretEncoderVoltage, turretEncoderValid ? "valid" : "INVALID");
        telemetry.addLine("Keep pollen turret physically at -90 deg until Start");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(START_POSE);
        turretEncoderVoltage = turretEncoder.getVoltage();
        turretEncoderValid = isEncoderVoltageValid(turretEncoderVoltage);
        if (turretEncoderValid) {
            turretTracker.update(turretEncoderVoltage);
            currentTurretAngle = turretTracker.getTurretAngle();
            previousTurretAngle = currentTurretAngle;
        }
        turretLoopTimer.reset();
        targetBackCell = false;
        flywheelsEnabled = true;
        setState(AutoState.FIRST_SHOT_WARMUP);
    }

    @Override
    public void loop() {
        setFlowersUp();
        follower.update();
        if (state == AutoState.TURRET_TO_ZERO) {
            updateTurretToZero();
        } else {
            updateTurretTracking(follower.pose());
        }
        robot.updateShootingSequence();
        updateFlywheels();

        switch (state) {
            case FIRST_SHOT_WARMUP:
                if (stateTimer.seconds() >= SHOOTER_WARMUP_SECONDS) {
                    robot.toggleShootingSequence();
                    setState(AutoState.FIRST_SHOT);
                }
                break;

            case FIRST_SHOT:
                if (!robot.isShootingSequenceActive()) {
                    closeGates();
                    robot.collect(COLLECTION_POWER);
                    follower.follow(collectionPath);
                    setState(AutoState.COLLECTING);
                }
                break;

            case COLLECTING:
                if (!follower.isBusy()) {
                    follower.hold(COLLECTION_POSE);
                    setState(AutoState.COLLECTION_DWELL);
                } else if (stateTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
                    finishAuto("Collection path timed out");
                }
                break;

            case COLLECTION_DWELL:
                if (stateTimer.seconds() >= COLLECTION_DWELL_SECONDS) {
                    robot.stopCollect();
                    targetBackCell = true;
                    follower.follow(secondShotPath);
                    setState(AutoState.MOVING_TO_SECOND_SHOT);
                }
                break;

            case MOVING_TO_SECOND_SHOT:
                if (!follower.isBusy()) {
                    follower.hold(SECOND_SHOT_POSE);
                    flywheelsEnabled = true;
                    setState(AutoState.SECOND_SHOT_WARMUP);
                } else if (stateTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
                    finishAuto("Path 2 timed out");
                }
                break;

            case SECOND_SHOT_WARMUP:
                if (stateTimer.seconds() >= SHOOTER_WARMUP_SECONDS
                        && isTurretAimed()) {
                    robot.toggleShootingSequence();
                    setState(AutoState.SECOND_SHOT);
                } else if (stateTimer.seconds() >= SECOND_SHOT_AIM_TIMEOUT_SECONDS) {
                    finishAuto("Second-shot turret aim timed out");
                }
                break;

            case SECOND_SHOT:
                if (!robot.isShootingSequenceActive()) {
                    closeGates();
                    follower.hold(PATH_3_START_POSE);
                    setState(AutoState.TURN_FOR_PATH_3);
                }
                break;

            case TURN_FOR_PATH_3:
                double path3HeadingError = Math.abs(wrapRadians(
                        PATH_3_START_POSE.heading() - follower.pose().heading()
                ));
                if (path3HeadingError <= PATH_3_HEADING_TOLERANCE_RAD) {
                    follower.follow(finalPath);
                    setState(AutoState.FINAL_PATH);
                } else if (stateTimer.seconds() >= PATH_3_TURN_TIMEOUT_SECONDS) {
                    finishAuto("Turn for Path 3 timed out");
                }
                break;

            case FINAL_PATH:
                if (!follower.isBusy()) {
                    follower.hold(FINAL_POSE);
                    setState(AutoState.FINAL_POSE_SETTLE);
                } else if (stateTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
                    finishAuto("Path 3 timed out");
                }
                break;

            case FINAL_POSE_SETTLE:
                if (isAtFinalPose()) {
                    setState(AutoState.TURRET_TO_ZERO);
                } else if (stateTimer.seconds() >= FINAL_POSE_SETTLE_TIMEOUT_SECONDS) {
                    finishAuto("Final pose settle timed out");
                }
                break;

            case TURRET_TO_ZERO:
                if (turretEncoderValid
                        && turretZeroed
                        && Math.abs(turretError) <= AIM_TOLERANCE_RAD
                        && isAtFinalPose()) {
                    finishAuto("Complete");
                } else if (stateTimer.seconds() >= TURRET_ZERO_TIMEOUT_SECONDS) {
                    finishAuto("Complete - turret zero timed out");
                }
                break;

            case DONE:
                break;
        }

        Pose pose = follower.pose();
        telemetry.addData("State", state);
        telemetry.addData("Pose", "x %.2f, y %.2f, h %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Path busy", follower.isBusy());
        telemetry.addData("Drive powers", "LF %.2f RF %.2f LR %.2f RR %.2f",
                drivetrain.wheelPowers[0], drivetrain.wheelPowers[1],
                drivetrain.wheelPowers[2], drivetrain.wheelPowers[3]);
        if (state == AutoState.TURRET_TO_ZERO) {
            telemetry.addLine("Turret target: 0 deg final reset");
        } else {
            telemetry.addData("Cell target", "%s: x %.2f, y %.2f",
                    targetBackCell ? "BACK" : "AUDIENCE",
                    CELL_TARGET_X_IN,
                    activeCellTargetY());
        }
        telemetry.addData("Turret", "target %.1f, current %.1f, error %.1f deg",
                Math.toDegrees(requestedTurretAngle),
                Math.toDegrees(currentTurretAngle),
                Math.toDegrees(turretError));
        telemetry.addData("Turret power", "%.3f", turretPower);
        telemetry.addData("Turret tracking", "encoder %s, zeroed %s, limits %s",
                turretEncoderValid, turretZeroed, turretTargetWithinLimits);
        telemetry.addData("Turret aimed", isTurretAimed());
        telemetry.addData("Sequence active", robot.isShootingSequenceActive());
        telemetry.addData("Intake / transfer", "%.2f / %.2f",
                robot.intake.getPower(), robot.transfer.getPower());
        telemetry.addData("Flowers", "LOCKED UP (L %.2f, R %.2f)",
                robot.flowerL.getPosition(), robot.flowerR.getPosition());
        telemetry.addData("Pollen", "target %.0f, actual %.0f RPM, power %.3f",
                System.pollenTpsToRpm(pollenTargetTps),
                System.pollenTpsToRpm(robot.pollenShooter.getVelocity()),
                pollenPower);
        telemetry.addData("Pollen distance", "actual %.2f in, formula %.2f in%s",
                pollenGoalDistanceIn,
                pollenRpmDistanceIn,
                pollenDistanceClamped ? " (CLAMPED)" : "");
        telemetry.addData("Nectar", "target %.0f, actual %.0f RPM, power %.3f",
                System.nectarTpsToRpm(NECTAR_TARGET_TPS),
                System.nectarTpsToRpm(robot.nectarShooter.getVelocity()),
                nectarPower);
        if (!stopReason.isEmpty()) {
            telemetry.addData("Result", stopReason);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        stopAllOutputs();
    }

    private void setState(AutoState newState) {
        state = newState;
        stateTimer.reset();
    }

    private void closeGates() {
        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
    }

    private void setFlowersUp() {
        robot.flowerL.setPosition(1.0 - FLOWERS_UP_POSITION);
        robot.flowerR.setPosition(FLOWERS_UP_POSITION);
    }

    private double activeCellTargetY() {
        return targetBackCell ? BACK_CELL_Y_IN : AUDIENCE_CELL_Y_IN;
    }

    private boolean isTurretAimed() {
        return turretEncoderValid
                && turretZeroed
                && turretTargetWithinLimits
                && Math.abs(turretError) <= AIM_TOLERANCE_RAD;
    }

    private boolean isAtFinalPose() {
        Pose pose = follower.pose();
        double positionError = Math.hypot(
                FINAL_POSE.x() - pose.x(),
                FINAL_POSE.y() - pose.y()
        );
        double headingError = Math.abs(wrapRadians(
                FINAL_POSE.heading() - pose.heading()
        ));
        return positionError <= FINAL_POSE_TOLERANCE_IN
                && headingError <= FINAL_HEADING_TOLERANCE_RAD;
    }

    private void updateTurretTracking(Pose robotPose) {
        turretEncoderVoltage = turretEncoder.getVoltage();
        turretEncoderValid = isEncoderVoltageValid(turretEncoderVoltage);
        if (turretEncoderValid) {
            turretTracker.update(turretEncoderVoltage);
            currentTurretAngle = turretTracker.getTurretAngle();
        }

        double deltaTime = Math.max(turretLoopTimer.seconds(), 0.001);
        turretLoopTimer.reset();
        double turretVelocity = (currentTurretAngle - previousTurretAngle)
                / deltaTime;
        previousTurretAngle = currentTurretAngle;

        double poseHeading = robotPose.heading();
        boolean poseValid = Double.isFinite(robotPose.x())
                && Double.isFinite(robotPose.y())
                && Double.isFinite(poseHeading);

        turretPower = 0.0;
        turretTargetWithinLimits = false;
        if (poseValid) {
            double targetY = activeCellTargetY();
            double headingCos = Math.cos(poseHeading);
            double headingSin = Math.sin(poseHeading);
            double turretX = robotPose.x()
                    + TURRET_FORWARD_OFFSET_IN * headingCos
                    - TURRET_LEFT_OFFSET_IN * headingSin;
            double turretY = robotPose.y()
                    + TURRET_FORWARD_OFFSET_IN * headingSin
                    + TURRET_LEFT_OFFSET_IN * headingCos;

            pollenGoalDistanceIn = Math.hypot(
                    CELL_TARGET_X_IN - turretX,
                    targetY - turretY
            );
            pollenRpmDistanceIn = Range.clip(
                    pollenGoalDistanceIn,
                    MIN_CALIBRATED_DISTANCE_IN,
                    MAX_CALIBRATED_DISTANCE_IN
            );
            pollenDistanceClamped = pollenGoalDistanceIn != pollenRpmDistanceIn;
            double pollenTargetRpm = POLLEN_RPM_PER_INCH
                    * pollenRpmDistanceIn
                    + POLLEN_RPM_INTERCEPT;
            pollenTargetRpm = Math.round(pollenTargetRpm / POLLEN_RPM_STEP)
                    * POLLEN_RPM_STEP;
            pollenTargetTps = System.pollenRpmToTps(pollenTargetRpm);

            double targetFieldBearing = Math.atan2(
                    targetY - turretY,
                    CELL_TARGET_X_IN - turretX
            );
            requestedTurretAngle = wrapRadians(targetFieldBearing - poseHeading);
            turretTargetWithinLimits = requestedTurretAngle
                    >= SOFT_MIN_TURRET_ANGLE_RAD
                    && requestedTurretAngle <= SOFT_MAX_TURRET_ANGLE_RAD;
            targetTurretAngle = Range.clip(
                    requestedTurretAngle,
                    SOFT_MIN_TURRET_ANGLE_RAD,
                    SOFT_MAX_TURRET_ANGLE_RAD
            );
            turretError = targetTurretAngle - currentTurretAngle;

            if (turretEncoderValid && turretZeroed
                    && Math.abs(turretError) > AIM_TOLERANCE_RAD) {
                turretPower = TURRET_KP * turretError
                        - TURRET_KD * turretVelocity
                        + Math.copySign(TURRET_KS, turretError);
                turretPower = Range.clip(
                        turretPower,
                        -MAX_AUTO_AIM_POWER,
                        MAX_AUTO_AIM_POWER
                );
                turretPower = applyTurretLimits(turretPower, currentTurretAngle);
            }
        }

        robot.pollenTurret.setPower(TURRET_POWER_SIGN * turretPower);
    }

    private void updateTurretToZero() {
        turretEncoderVoltage = turretEncoder.getVoltage();
        turretEncoderValid = isEncoderVoltageValid(turretEncoderVoltage);
        if (turretEncoderValid) {
            turretTracker.update(turretEncoderVoltage);
            currentTurretAngle = turretTracker.getTurretAngle();
        }

        double deltaTime = Math.max(turretLoopTimer.seconds(), 0.001);
        turretLoopTimer.reset();
        double turretVelocity = (currentTurretAngle - previousTurretAngle)
                / deltaTime;
        previousTurretAngle = currentTurretAngle;

        requestedTurretAngle = 0.0;
        targetTurretAngle = 0.0;
        turretTargetWithinLimits = true;
        turretError = targetTurretAngle - currentTurretAngle;
        turretPower = 0.0;

        if (turretEncoderValid
                && turretZeroed
                && Math.abs(turretError) > AIM_TOLERANCE_RAD) {
            turretPower = TURRET_KP * turretError
                    - TURRET_KD * turretVelocity
                    + Math.copySign(TURRET_KS, turretError);
            turretPower = Range.clip(
                    turretPower,
                    -MAX_AUTO_AIM_POWER,
                    MAX_AUTO_AIM_POWER
            );
            turretPower = applyTurretLimits(turretPower, currentTurretAngle);
        }

        robot.pollenTurret.setPower(TURRET_POWER_SIGN * turretPower);
    }

    private void updateFlywheels() {
        if (!flywheelsEnabled) {
            stopFlywheels();
            return;
        }

        double batteryVoltage = robot.getBatteryVoltage(hardwareMap);
        pollenPower = calculateFlywheelPower(
                pollenTargetTps,
                robot.pollenShooter.getVelocity(),
                POLLEN_KS,
                POLLEN_KV,
                POLLEN_KP,
                batteryVoltage
        );
        nectarPower = calculateFlywheelPower(
                NECTAR_TARGET_TPS,
                robot.nectarShooter.getVelocity(),
                NECTAR_KS,
                NECTAR_KV,
                NECTAR_KP,
                batteryVoltage
        );
        robot.pollenShooter.setPower(pollenPower);
        robot.nectarShooter.setPower(nectarPower);
    }

    private static double calculateFlywheelPower(
            double targetTps,
            double actualTps,
            double kS,
            double kV,
            double kP,
            double batteryVoltage
    ) {
        double power = kS * Math.signum(targetTps)
                + kV * targetTps
                + kP * (targetTps - actualTps);
        if (batteryVoltage > 0.0 && Double.isFinite(batteryVoltage)) {
            power *= 12.0 / batteryVoltage;
        }
        return Range.clip(power, 0.0, 1.0);
    }

    private void stopFlywheels() {
        pollenPower = 0.0;
        nectarPower = 0.0;
        robot.pollenShooter.setPower(0.0);
        robot.nectarShooter.setPower(0.0);
    }

    private void finishAuto(String reason) {
        stopReason = reason;
        stopAllOutputs();
        state = AutoState.DONE;
        requestOpModeStop();
    }

    private void stopAllOutputs() {
        flywheelsEnabled = false;
        robot.cancelShootingSequence();
        robot.stopCollect();
        stopFlywheels();
        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);
        if (follower != null) {
            follower.stop();
        }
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

    private static ForesightConfig createForesightConfig() {
        return new ForesightConfig(c -> {
            Controller primaryForward = Controller.proportional(0.30);
            Controller secondaryForward = Controller.proportional(0.10);
            Controller primaryStrafe = Controller.proportional(0.30);
            Controller secondaryStrafe = Controller.proportional(0.10);

            c.forwardTranslational.set(
                    Controller.piecewise(secondaryForward).put(2.5, primaryForward)
            );
            c.strafeTranslational.set(
                    Controller.piecewise(secondaryStrafe).put(2.5, primaryStrafe)
            );
            c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
            c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));
            c.headingFeedback.set(Controller.proportional(5.258721785960744));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(
                    0.05642143125655298,
                    0.0063829525363003695
            ));
            c.linearBrakeCoefficients.set(Matrix.diag(
                    0.10605894992901523,
                    0.08719146175596092
            ));
            c.quadraticBrakeCoefficients.set(Matrix.diag(
                    0.0014663966976606565,
                    0.0013837064502458813
            ));
            c.maxAchievableForwardVelocity.set(75.0);
            c.maxAchievableStrafeVelocity.set(65.0);
            c.naturalForwardDeceleration.set(85.01144677379789);
            c.naturalStrafeDeceleration.set(104.49787535782846);

            // Keep the first field test controlled. Raise only after AutoTune.
            c.maxPathSpeed.set(0.60);
        });
    }
}
