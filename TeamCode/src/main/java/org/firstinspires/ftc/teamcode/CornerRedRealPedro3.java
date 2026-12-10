package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Corner Red Real Pedro3", group = "Main")
public class CornerRedRealPedro3 extends OpMode {
    private static final double DEFAULT_PATH_POWER = 0.8;
    private static final double COLLECTION_PATH_POWER = 0.5;
    private static final double COLLECTION_POWER = 1.0;
    private static final double CLEANUP_SECONDS = 0.8;
    private static final double SHOT_COOLDOWN_SECONDS = 0.8;
    private static final double PATH_TIMEOUT_SECONDS = 12.0;

    private static final double POLLEN_TARGET_TPS = System.pollenRpmToTps(2800.0);
    private static final double NECTAR_TARGET_TPS = System.nectarRpmToTps(1440.0);
    private static final double POLLEN_KS = 0.11;
    private static final double POLLEN_KV = 0.00037;
    private static final double POLLEN_KP = 0.00660;
    private static final double NECTAR_KS = 0.035;
    private static final double NECTAR_KV = 0.00037;
    private static final double NECTAR_KP = 0.00350;

    private static final double POLLEN_GATE_CLOSED_POSITION = 1.0;
    private static final double NECTAR_GATE_CLOSED_POSITION = 1.0;
    private static final double FLOWERS_UP_POSITION = 0.078888;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(117.98130841121495, 129.19626168224298, 314);

    private final Pose path1End = poseFactory.of(90.393, 89.495, 40);

    private final Pose path2Start = poseFactory.of(90.393, 89.495, 360);
    private final Pose path2Control = poseFactory.of(89.495, 81.869, 0);
    private final Pose path2End = poseFactory.of(128.523, 84.112, 360);

    private final Pose path3Start = poseFactory.of(128.523, 84.112, 360);
    private final Pose path3End = poseFactory.of(90.617, 89.944, 40);

    private final Pose path4Start = poseFactory.of(90.617, 89.944, 360);
    private final Pose path4Control = poseFactory.of(84.336, 50.467, 0);
    private final Pose path4End = poseFactory.of(132.561, 57.421, 360);

    private final Pose path5Start = poseFactory.of(132.561, 57.421, 360);
    private final Pose path5Control = poseFactory.of(84.561, 69.533, 0);
    private final Pose path5End = poseFactory.of(89.495, 89.495, 40);

    private final Pose path6Start = poseFactory.of(89.495, 89.495, 40);
    private final Pose path6End = poseFactory.of(99.589, 35.664, 360);

    private final Pose path7Start = poseFactory.of(99.589, 35.664, 360);
    private final Pose path7End = poseFactory.of(131.664, 35.664, 360);

    private final Pose path8Start = poseFactory.of(131.664, 35.664, 360);
    private final Pose path8Control = poseFactory.of(88.820, 61.883, 0);
    private final Pose path8End = poseFactory.of(115.951, 71.875, 360);

    private enum AutoState {
        SEG1,
        SEG1_SHOOT,
        SEG1_COOLDOWN,
        SEG2_MOVE,
        SEG2_CLEANUP,
        SEG3,
        SEG3_SHOOT,
        SEG3_COOLDOWN,
        SEG4,
        SEG4_CLEANUP,
        SEG5,
        SEG5_SHOOT,
        SEG5_COOLDOWN,
        SEG6_MOVE,
        SEG7,
        SEG7_CLEANUP,
        SEG8,
        FINISHED
    }

    private final ElapsedTime stateTimer = new ElapsedTime();

    private System robot;
    private Follower follower;
    private ForesightConfig foresightConfig;
    private AutoState state = AutoState.FINISHED;

    private Path path1;
    private Path path2;
    private Path path3;
    private Path path4;
    private Path path5;
    private Path path6;
    private Path path7;
    private Path path8;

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

        foresightConfig = createForesightConfig();
        follower = new Follower(
                new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                new Mecanum(hardwareMap, Constants.drivetrainConfig),
                new Foresight(foresightConfig)
        );
        follower.setPose(start);
        buildPaths();

        closeGates();
        setFlowersUp();
        robot.stopCollect();
        robot.stopShooter();
        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);

        telemetry.addLine("Corner Red Real Pedro3 ready");
        telemetry.addData("Start", "x %.3f, y %.3f, h 314 deg", start.x(), start.y());
        telemetry.addLine("8 paths: shoot after 1, 3, and 5; collect on 2, 4, and 7");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        closeGates();
        setFlowersUp();
        robot.stopCollect();
        robot.stopShooter();
    }

    @Override
    public void start() {
        follower.setPose(start);
        follower.follow(path1);
        setState(AutoState.SEG1);
    }

    @Override
    public void loop() {
        follower.update();
        robot.updateShootingSequence();
        updateFlywheels();
        setFlowersUp();

        switch (state) {
            case SEG1:
                if (pathFinished()) {
                    startShot(AutoState.SEG1_SHOOT);
                } else {
                    checkPathTimeout("Path 1 timed out");
                }
                break;

            case SEG1_SHOOT:
                if (!robot.isShootingSequenceActive()) {
                    closeGates();
                    robot.stopCollect();
                    setState(AutoState.SEG1_COOLDOWN);
                }
                break;

            case SEG1_COOLDOWN:
                if (stateTimer.seconds() >= SHOT_COOLDOWN_SECONDS) {
                    startCollecting(path2, AutoState.SEG2_MOVE);
                }
                break;

            case SEG2_MOVE:
                if (pathFinished()) {
                    startCleanup(AutoState.SEG2_CLEANUP);
                } else {
                    checkPathTimeout("Path 2 timed out");
                }
                break;

            case SEG2_CLEANUP:
                if (stateTimer.seconds() >= CLEANUP_SECONDS) {
                    robot.stopCollect();
                    follower.follow(path3);
                    setState(AutoState.SEG3);
                }
                break;

            case SEG3:
                if (pathFinished()) {
                    startShot(AutoState.SEG3_SHOOT);
                } else {
                    checkPathTimeout("Path 3 timed out");
                }
                break;

            case SEG3_SHOOT:
                if (!robot.isShootingSequenceActive()) {
                    closeGates();
                    robot.stopCollect();
                    setState(AutoState.SEG3_COOLDOWN);
                }
                break;

            case SEG3_COOLDOWN:
                if (stateTimer.seconds() >= SHOT_COOLDOWN_SECONDS) {
                    startCollecting(path4, AutoState.SEG4);
                }
                break;

            case SEG4:
                if (pathFinished()) {
                    startCleanup(AutoState.SEG4_CLEANUP);
                } else {
                    checkPathTimeout("Path 4 timed out");
                }
                break;

            case SEG4_CLEANUP:
                if (stateTimer.seconds() >= CLEANUP_SECONDS) {
                    robot.stopCollect();
                    follower.follow(path5);
                    setState(AutoState.SEG5);
                }
                break;

            case SEG5:
                if (pathFinished()) {
                    startShot(AutoState.SEG5_SHOOT);
                } else {
                    checkPathTimeout("Path 5 timed out");
                }
                break;

            case SEG5_SHOOT:
                if (!robot.isShootingSequenceActive()) {
                    closeGates();
                    robot.stopCollect();
                    setState(AutoState.SEG5_COOLDOWN);
                }
                break;

            case SEG5_COOLDOWN:
                if (stateTimer.seconds() >= SHOT_COOLDOWN_SECONDS) {
                    follower.follow(path6);
                    setState(AutoState.SEG6_MOVE);
                }
                break;

            case SEG6_MOVE:
                if (pathFinished()) {
                    startCollecting(path7, AutoState.SEG7);
                } else {
                    checkPathTimeout("Path 6 timed out");
                }
                break;

            case SEG7:
                if (pathFinished()) {
                    startCleanup(AutoState.SEG7_CLEANUP);
                } else {
                    checkPathTimeout("Path 7 timed out");
                }
                break;

            case SEG7_CLEANUP:
                if (stateTimer.seconds() >= CLEANUP_SECONDS) {
                    robot.stopCollect();
                    follower.follow(path8);
                    setState(AutoState.SEG8);
                }
                break;

            case SEG8:
                if (pathFinished()) {
                    finish("Complete");
                } else {
                    checkPathTimeout("Path 8 timed out");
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
        telemetry.addData("State time", "%.2f s", stateTimer.seconds());
        telemetry.addData("Shoot sequence", robot.isShootingSequenceActive()
                ? "ACTIVE" : "IDLE");
        telemetry.addData("Intake / transfer", "%.2f / %.2f",
                robot.intake.getPower(), robot.transfer.getPower());
        telemetry.addData("Pollen", "target 2800, actual %.0f RPM, power %.3f",
                System.pollenTpsToRpm(robot.pollenShooter.getVelocity()), pollenPower);
        telemetry.addData("Nectar", "target 1440, actual %.0f RPM, power %.3f",
                System.nectarTpsToRpm(robot.nectarShooter.getVelocity()), nectarPower);
        if (!result.isEmpty()) {
            telemetry.addData("Result", result);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        stopAll();
    }

    private void buildPaths() {
        path1 = line(start, path1End)
                .linear(start, path1End)
                .with(foresightConfig.maxPathSpeed.at(DEFAULT_PATH_POWER));

        path2 = curve(path2Start, path2Control, path2End)
                .linear(path2Start, path2End)
                .with(foresightConfig.maxPathSpeed.at(COLLECTION_PATH_POWER));

        path3 = line(path3Start, path3End)
                .linear(path3Start, path3End)
                .with(foresightConfig.maxPathSpeed.at(DEFAULT_PATH_POWER));

        path4 = curve(path4Start, path4Control, path4End)
                .linear(path4Start, path4End)
                .with(foresightConfig.maxPathSpeed.at(COLLECTION_PATH_POWER));

        path5 = curve(path5Start, path5Control, path5End)
                .linear(path5Start, path5End)
                .with(foresightConfig.maxPathSpeed.at(DEFAULT_PATH_POWER));

        path6 = line(path6Start, path6End)
                .linear(path6Start, path6End)
                .with(foresightConfig.maxPathSpeed.at(DEFAULT_PATH_POWER));

        path7 = line(path7Start, path7End)
                .linear(path7Start, path7End)
                .with(foresightConfig.maxPathSpeed.at(COLLECTION_PATH_POWER));

        path8 = curve(path8Start, path8Control, path8End)
                .linear(path8Start, path8End)
                .with(foresightConfig.maxPathSpeed.at(DEFAULT_PATH_POWER));
    }

    private boolean pathFinished() {
        return !follower.isBusy();
    }

    private void startShot(AutoState shootingState) {
        robot.stopCollect();
        closeGates();
        if (robot.isShootingSequenceActive()) {
            robot.cancelShootingSequence();
        }
        robot.toggleShootingSequence();
        setState(shootingState);
    }

    private void startCollecting(Path path, AutoState movingState) {
        closeGates();
        robot.collect(COLLECTION_POWER);
        follower.follow(path);
        setState(movingState);
    }

    private void startCleanup(AutoState cleanupState) {
        robot.stopIntake();
        robot.transfer(COLLECTION_POWER);
        setState(cleanupState);
    }

    private void setState(AutoState newState) {
        state = newState;
        stateTimer.reset();
    }

    private void checkPathTimeout(String reason) {
        if (stateTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
            finish(reason);
        }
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

    private void closeGates() {
        robot.setPollenGate(POLLEN_GATE_CLOSED_POSITION);
        robot.setNectarGate(NECTAR_GATE_CLOSED_POSITION);
    }

    private void setFlowersUp() {
        robot.flowerL.setPosition(1.0 - FLOWERS_UP_POSITION);
        robot.flowerR.setPosition(FLOWERS_UP_POSITION);
    }

    private void finish(String reason) {
        result = reason;
        stopAll();
        state = AutoState.FINISHED;
        requestOpModeStop();
    }

    private void stopAll() {
        if (robot != null) {
            robot.cancelShootingSequence();
            robot.stopCollect();
            robot.stopShooter();
            robot.pollenTurret.setPower(0.0);
            robot.nectarTurret.setPower(0.0);
            closeGates();
        }
        if (follower != null) {
            follower.stop();
        }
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
            c.maxPathSpeed.set(DEFAULT_PATH_POWER);
        });
    }
}
