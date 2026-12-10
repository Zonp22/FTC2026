package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.PoseFactory;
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

/**
 * Runs path 1, shoots at the audience CELL, then runs paths 2-4.
 * The red OpMode rotates the route and aiming point 180 degrees around field center.
 *
 * The shooter, feed sequence, and trigonometric turret aiming intentionally
 * match Triganometry_blue.
 */
@Autonomous(name = "Blue Half Auto", group = "Main")
public class BlueHalfAuto extends OpMode {
    private static final double PATH_POWER = 0.65;
    private static final double PATH_TIMEOUT_SECONDS = 8.0;
    private static final double TURRET_POSITION_TIMEOUT_SECONDS = 6.0;
    private static final double MIN_POST_PATH_SPINUP_SECONDS = 1.0;
    private static final double AIM_TIMEOUT_SECONDS = 4.0;

    // Shooter values from Triganometry_blue.
    private static final double POLLEN_KS = 0.1;
    private static final double POLLEN_KV = 0.00035;
    private static final double POLLEN_KP = 0.00550;
    private static final double NECTAR_KS = 0.035;
    private static final double NECTAR_KV = 0.00039;
    private static final double NECTAR_KP = 0.0062;
    private static final double POLLEN_TARGET_TPS = System.pollenRpmToTps(2800.0);
    private static final double NECTAR_TARGET_TPS = System.nectarRpmToTps(1400.0);

    private static final double POLLEN_GATE_CLOSED_POSITION = 1.0;
    private static final double NECTAR_GATE_CLOSED_POSITION = 1.0;
    private static final double FLOWERS_UP_POSITION = 0.2;

    private static final double FIELD_SIZE_IN = 144.0;
    private static final double BLUE_TARGET_X_IN = 84.2;
    private static final double BLUE_TARGET_Y_IN = 58.97;
    private static final double TURRET_FORWARD_OFFSET_IN = -3.21374;
    private static final double TURRET_LEFT_OFFSET_IN = 0.0;

    private static final String TURRET_ENCODER_NAME = "pollenturretencoder";
    private static final double ENCODER_MIN_VOLTAGE = 0.0;
    private static final double ENCODER_MAX_VOLTAGE = 3.236;
    private static final double ENCODER_VALID_MARGIN_VOLTAGE = 0.025;
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.75;
    private static final double TURRET_ENCODER_SIGN = 1.0;
    private static final double TURRET_POWER_SIGN = 1.0;
    private static final double TURRET_KP = 0.8;
    private static final double TURRET_KD = 0.0;
    private static final double TURRET_KS = 0.04;
    private static final double MAX_AUTO_AIM_POWER = 0.6;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double TURRET_PARK_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double MIN_TURRET_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double MAX_TURRET_ANGLE_RAD = Math.toRadians(85.0);
    private static final double TURRET_LIMIT_MARGIN_RAD = Math.toRadians(5.0);
    private static final double SOFT_MIN_TURRET_ANGLE_RAD =
            MIN_TURRET_ANGLE_RAD + TURRET_LIMIT_MARGIN_RAD;
    private static final double SOFT_MAX_TURRET_ANGLE_RAD =
            MAX_TURRET_ANGLE_RAD - TURRET_LIMIT_MARGIN_RAD;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final boolean redAlliance;
    private final double hiveX;
    private final double targetY;
    private final Pose startPose;
    private final Pose path1EndPose;
    private final Pose path2StartPose;
    private final Pose path2EndPose;
    private final Pose path3EndPose;
    private final Pose path4EndPose;

    public BlueHalfAuto() {
        this(false);
    }

    protected BlueHalfAuto(boolean redAlliance) {
        this.redAlliance = redAlliance;
        hiveX = routeCoordinate(BLUE_TARGET_X_IN);
        targetY = routeCoordinate(BLUE_TARGET_Y_IN);

        startPose = routePose(83.9868, 133.3136, 0.0);
        path1EndPose = routePose(84.0, 119.5823, 270.0);
        path2StartPose = routePose(84.0, 119.5823, 180.0);
        path2EndPose = routePose(120.0, 119.1524, 180.0);
        path3EndPose = routePose(120.0, 40, 180.0);
        path4EndPose = routePose(140.0, 40, 180.0);
    }

    private double routeCoordinate(double blueCoordinate) {
        return redAlliance ? FIELD_SIZE_IN - blueCoordinate : blueCoordinate;
    }

    private Pose routePose(double blueX, double blueY, double blueHeadingDeg) {
        double headingDeg = redAlliance ? (blueHeadingDeg + 180.0) % 360.0 : blueHeadingDeg;
        return poseFactory.of(routeCoordinate(blueX), routeCoordinate(blueY), headingDeg);
    }

    private enum AutoState {
        TURRET_TO_ZERO,
        FOLLOWING_PATH_1,
        WAITING_TO_SHOOT,
        SHOOTING,
        PARKING_TURRET_BEFORE_PATH_2,
        FOLLOWING_PATH_2,
        FOLLOWING_PATH_3,
        FOLLOWING_PATH_4,
        FINISHED
    }

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime turretLoopTimer = new ElapsedTime();

    private System robot;
    private Follower follower;
    private Path path1;
    private Path path2;
    private Path path3;
    private Path path4;
    private AnalogInput turretEncoder;
    private TurretEncoderTracker turretTracker;
    private AutoState state = AutoState.FINISHED;

    private boolean turretZeroed;
    private boolean encoderValid;
    private boolean poseValid;
    private boolean targetWithinLimits;
    private boolean aimed;
    private double encoderVoltage;
    private double currentTurretAngle;
    private double previousTurretAngle;
    private double requestedTurretAngle;
    private double turretError;
    private double turretPower;
    private double pollenPower;
    private double nectarPower;
    private String result = "";

    @Override
    public void init() {
        robot = new System();
        robot.motorSetup(hardwareMap, robot.motorConfigs);
        robot.servoSetup(hardwareMap, robot.servoConfigs);
        robot.setDirection(robot.motorReverses);
        robot.setEncoder(robot.motorEncodes);
        robot.pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        turretEncoder = hardwareMap.get(AnalogInput.class, TURRET_ENCODER_NAME);
        encoderVoltage = turretEncoder.getVoltage();
        turretTracker = new TurretEncoderTracker(encoderVoltage);
        encoderValid = isEncoderVoltageValid(encoderVoltage);
        if (encoderValid) {
            turretTracker.setCurrentAngle(TURRET_PARK_ANGLE_RAD);
            turretZeroed = true;
        }

        ForesightConfig foresightConfig = createForesightConfig();
        follower = new Follower(
                new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                new Mecanum(hardwareMap, Constants.drivetrainConfig),
                new Foresight(foresightConfig)
        );
        follower.setPose(startPose);
        path1 = line(startPose, path1EndPose)
                .linear(startPose, path1EndPose)
                .with(foresightConfig.maxPathSpeed.at(PATH_POWER));
        path2 = line(path2StartPose, path2EndPose)
                .linear(path2StartPose, path2EndPose)
                .with(foresightConfig.maxPathSpeed.at(PATH_POWER));
        path3 = line(path2EndPose, path3EndPose)
                .linear(path2EndPose, path3EndPose)
                .with(foresightConfig.maxPathSpeed.at(PATH_POWER));
        path4 = line(path3EndPose, path4EndPose)
                .linear(path3EndPose, path4EndPose)
                .with(foresightConfig.maxPathSpeed.at(PATH_POWER));

        stopMechanisms();
        setFlowersUp();

        telemetry.addLine(redAlliance ? "Red Half Auto ready" : "Blue Half Auto ready");
        telemetry.addData("INIT turret placement", "%+.0f deg",
                Math.toDegrees(TURRET_PARK_ANGLE_RAD));
        telemetry.addData("Post-shot turret park", "%+.0f deg",
                Math.toDegrees(TURRET_PARK_ANGLE_RAD));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        setFlowersUp();
        closeGates();
        robot.stopCollect();
        robot.stopShooter();
        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);

        encoderVoltage = turretEncoder.getVoltage();
        encoderValid = isEncoderVoltageValid(encoderVoltage);
        if (encoderValid) {
            turretTracker.update(encoderVoltage);
            turretTracker.setCurrentAngle(TURRET_PARK_ANGLE_RAD);
            currentTurretAngle = TURRET_PARK_ANGLE_RAD;
            turretZeroed = true;
        }

        telemetry.addData("Turret reference", "%.1f deg",
                Math.toDegrees(currentTurretAngle));
        telemetry.addData("Encoder", "%.4f V (%s)", encoderVoltage,
                encoderValid ? "valid" : "INVALID");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(startPose);
        previousTurretAngle = turretTracker.getTurretAngle();
        turretLoopTimer.reset();
        follower.hold(startPose);
        setState(AutoState.TURRET_TO_ZERO);
    }

    @Override
    public void loop() {
        follower.update();
        robot.updateShootingSequence();
        if (state == AutoState.PARKING_TURRET_BEFORE_PATH_2
                || isPostShotPath()) {
            robot.stopShooter();
        } else {
            updateFlywheels();
        }

        if (isPostShotPath()) {
            robot.pollenTurret.setPower(0.0);
            robot.nectarTurret.setPower(0.0);
            turretPower = 0.0;
            aimed = false;
        } else {
            updateTurretAim();
        }
        setFlowersUp();

        switch (state) {
            case TURRET_TO_ZERO:
                if (aimed) {
                    follower.follow(path1);
                    setState(AutoState.FOLLOWING_PATH_1);
                } else if (stateTimer.seconds() >= TURRET_POSITION_TIMEOUT_SECONDS) {
                    finish("Turret failed to reach 0 deg");
                }
                break;

            case FOLLOWING_PATH_1:
                if (!follower.isBusy()) {
                    follower.hold(path1EndPose);
                    setState(AutoState.WAITING_TO_SHOOT);
                } else if (stateTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
                    finish("Path 1 timed out");
                }
                break;

            case WAITING_TO_SHOOT:
                if (aimed && stateTimer.seconds() >= MIN_POST_PATH_SPINUP_SECONDS) {
                    robot.toggleShootingSequence();
                    setState(AutoState.SHOOTING);
                } else if (stateTimer.seconds() >= AIM_TIMEOUT_SECONDS) {
                    finish("Shot cancelled: turret did not aim");
                }
                break;

            case SHOOTING:
                if (!robot.isShootingSequenceActive()) {
                    closeGates();
                    robot.stopCollect();
                    robot.stopShooter();
                    robot.nectarTurret.setPower(0.0);
                    follower.hold(path1EndPose);
                    setState(AutoState.PARKING_TURRET_BEFORE_PATH_2);
                }
                break;

            case PARKING_TURRET_BEFORE_PATH_2:
                if (aimed) {
                    robot.pollenTurret.setPower(0.0);
                    follower.follow(path2);
                    setState(AutoState.FOLLOWING_PATH_2);
                } else if (stateTimer.seconds() >= TURRET_POSITION_TIMEOUT_SECONDS) {
                    finish("Turret failed to reach its park angle before path 2");
                }
                break;

            case FOLLOWING_PATH_2:
                if (!follower.isBusy()) {
                    follower.follow(path3);
                    setState(AutoState.FOLLOWING_PATH_3);
                } else if (stateTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
                    finish("Path 2 timed out");
                }
                break;

            case FOLLOWING_PATH_3:
                if (!follower.isBusy()) {
                    follower.follow(path4);
                    setState(AutoState.FOLLOWING_PATH_4);
                } else if (stateTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
                    finish("Path 3 timed out");
                }
                break;

            case FOLLOWING_PATH_4:
                if (!follower.isBusy()) {
                    finish("Path 1, shot, and paths 2-4 complete");
                } else if (stateTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
                    finish("Path 4 timed out");
                }
                break;

            case FINISHED:
                break;
        }

        Pose pose = follower.pose();
        telemetry.addData("State", state);
        telemetry.addData("Pose", "x %.2f, y %.2f, h %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Path busy", follower.isBusy());
        telemetry.addData("Turret mode", state == AutoState.TURRET_TO_ZERO
                ? "ZERO"
                : state == AutoState.PARKING_TURRET_BEFORE_PATH_2
                        ? "PARK"
                        : isPostShotPath() ? "OFF" : "FIELD TARGET");
        telemetry.addData("Turret", "target %.1f, current %.1f, error %.1f deg",
                Math.toDegrees(requestedTurretAngle),
                Math.toDegrees(currentTurretAngle),
                Math.toDegrees(turretError));
        telemetry.addData("Aim", "aimed %s, encoder %s, pose %s, limits %s",
                aimed, encoderValid, poseValid, targetWithinLimits);
        telemetry.addData("Turret power", "%.3f", turretPower);
        telemetry.addData("Pollen", "target 2800, actual %.0f RPM, power %.3f",
                System.pollenTpsToRpm(robot.pollenShooter.getVelocity()), pollenPower);
        telemetry.addData("Nectar", "target 1400, actual %.0f RPM, power %.3f",
                System.nectarTpsToRpm(robot.nectarShooter.getVelocity()), nectarPower);
        telemetry.addData("Feed", robot.isShootingSequenceActive()
                ? "ACTIVE" : "IDLE");
        if (!result.isEmpty()) {
            telemetry.addData("Result", result);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        stopAll();
    }

    private void updateTurretAim() {
        encoderVoltage = turretEncoder.getVoltage();
        encoderValid = isEncoderVoltageValid(encoderVoltage);
        if (encoderValid) {
            turretTracker.update(encoderVoltage);
        }

        currentTurretAngle = turretTracker.getTurretAngle();
        double deltaTime = Math.max(turretLoopTimer.seconds(), 0.001);
        turretLoopTimer.reset();
        double turretVelocity = (currentTurretAngle - previousTurretAngle) / deltaTime;
        previousTurretAngle = currentTurretAngle;

        Pose robotPose = follower.pose();
        double poseHeading = robotPose.heading();
        poseValid = Double.isFinite(robotPose.x())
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

        boolean parkingTurret = state == AutoState.PARKING_TURRET_BEFORE_PATH_2;
        if (state == AutoState.TURRET_TO_ZERO) {
            requestedTurretAngle = 0.0;
        } else if (parkingTurret) {
            requestedTurretAngle = TURRET_PARK_ANGLE_RAD;
        } else {
            double targetFieldBearing = Math.atan2(
                    targetY - turretY,
                    hiveX - turretX
            );
            requestedTurretAngle = wrapRadians(targetFieldBearing - poseHeading);
        }
        double activeMinAngle = parkingTurret
                ? MIN_TURRET_ANGLE_RAD
                : SOFT_MIN_TURRET_ANGLE_RAD;
        double activeMaxAngle = SOFT_MAX_TURRET_ANGLE_RAD;
        targetWithinLimits = requestedTurretAngle >= activeMinAngle
                && requestedTurretAngle <= activeMaxAngle;
        double targetTurretAngle = Range.clip(
                requestedTurretAngle,
                activeMinAngle,
                activeMaxAngle
        );
        turretError = targetTurretAngle - currentTurretAngle;
        turretPower = 0.0;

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
                    turretPower, currentTurretAngle, activeMinAngle, activeMaxAngle);
        }

        robot.pollenTurret.setPower(TURRET_POWER_SIGN * turretPower);
        robot.nectarTurret.setPower(0.0);
        aimed = encoderValid
                && turretZeroed
                && poseValid
                && targetWithinLimits
                && Math.abs(turretError) <= AIM_TOLERANCE_RAD;
    }

    private void updateFlywheels() {
        double voltage = robot.getBatteryVoltage(hardwareMap);

        double pollenActualTps = robot.pollenShooter.getVelocity();
        pollenPower = POLLEN_KS * Math.signum(POLLEN_TARGET_TPS)
                + POLLEN_KV * POLLEN_TARGET_TPS
                + POLLEN_KP * (POLLEN_TARGET_TPS - pollenActualTps);

        double nectarActualTps = robot.nectarShooter.getVelocity();
        nectarPower = NECTAR_KS * Math.signum(NECTAR_TARGET_TPS)
                + NECTAR_KV * NECTAR_TARGET_TPS
                + NECTAR_KP * (NECTAR_TARGET_TPS - nectarActualTps);

        if (voltage > 0.0 && Double.isFinite(voltage)) {
            double voltageCompensation = 12.0 / voltage;
            pollenPower *= voltageCompensation;
            nectarPower *= voltageCompensation;
        }

        pollenPower = Range.clip(pollenPower, 0.0, 1.0);
        nectarPower = Range.clip(nectarPower, 0.0, 1.0);
        robot.pollenShooter.setPower(pollenPower);
        robot.nectarShooter.setPower(nectarPower);
    }

    private void setState(AutoState newState) {
        state = newState;
        stateTimer.reset();
    }

    private boolean isPostShotPath() {
        return state == AutoState.FOLLOWING_PATH_2
                || state == AutoState.FOLLOWING_PATH_3
                || state == AutoState.FOLLOWING_PATH_4;
    }

    private void setFlowersUp() {
        robot.flowerL.setPosition(1.0 - FLOWERS_UP_POSITION);
        robot.flowerR.setPosition(FLOWERS_UP_POSITION);
    }

    private void closeGates() {
        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
    }

    private void stopMechanisms() {
        robot.cancelShootingSequence();
        robot.stopCollect();
        robot.stopShooter();
        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);
        closeGates();
    }

    private void finish(String reason) {
        result = reason;
        stopAll();
        state = AutoState.FINISHED;
        requestOpModeStop();
    }

    private void stopAll() {
        if (robot != null) {
            stopMechanisms();
        }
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
                    * 2.0 * Math.PI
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

    private static double applyTurretLimits(double power, double turretAngle,
                                            double minAngle, double maxAngle) {
        if ((turretAngle <= minAngle && power < 0.0)
                || (turretAngle >= maxAngle && power > 0.0)) {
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
            c.maxPathSpeed.set(PATH_POWER);
        });
    }
}
