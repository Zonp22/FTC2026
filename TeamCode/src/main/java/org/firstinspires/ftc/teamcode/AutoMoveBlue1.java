package org.firstinspires.ftc.teamcode;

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
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoMoveBlue1", group = "Main")
public class AutoMoveBlue1 extends OpMode {
    private static final Pose START_POSE = new Pose(
            110.0937,
            8.2088,
            Math.toRadians(90.0)
    );
    private static final Pose END_POSE = new Pose(
            140.7705,
            51.2465,
            Math.toRadians(180.0)
    );

    private static final double PATH_TIMEOUT_SECONDS = 8.0;
    private static final double SETTLE_TIMEOUT_SECONDS = 4.0;
    private static final double POSITION_TOLERANCE_IN = 0.75;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(3.0);
    private static final double FLOWERS_UP_POSITION = 0.1;

    private static final String TURRET_ENCODER_NAME = "pollenturretencoder";
    private static final double ENCODER_MIN_VOLTAGE = 0.0;
    private static final double ENCODER_MAX_VOLTAGE = 3.236;
    private static final double ENCODER_VALID_MARGIN_VOLTAGE = 0.025;
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.75;
    private static final double TURRET_ENCODER_SIGN = 1.0;
    private static final double TURRET_POWER_SIGN = 1.0;
    private static final double TURRET_KP = 0.9;
    private static final double TURRET_KD = 0.0;
    private static final double TURRET_KS = 0.04;
    private static final double MAX_TURRET_POWER = 0.40;
    private static final double TURRET_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double INIT_TURRET_ANGLE_RAD = Math.toRadians(90.0);
    private static final double TURRET_STARTUP_TIMEOUT_SECONDS = 4.0;
    private static final double MIN_TURRET_ANGLE_RAD = Math.toRadians(-90.0);
    private static final double MAX_TURRET_ANGLE_RAD = Math.toRadians(90.0);
    private static final double TURRET_LIMIT_MARGIN_RAD = Math.toRadians(5.0);
    private static final double SOFT_MIN_TURRET_ANGLE_RAD =
            MIN_TURRET_ANGLE_RAD + TURRET_LIMIT_MARGIN_RAD;
    private static final double SOFT_MAX_TURRET_ANGLE_RAD =
            MAX_TURRET_ANGLE_RAD - TURRET_LIMIT_MARGIN_RAD;

    private enum State {
        ZEROING_TURRET,
        MOVING,
        SETTLING,
        DONE
    }

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime turretLoopTimer = new ElapsedTime();

    private System robot;
    private Follower follower;
    private Path path;
    private AnalogInput turretEncoder;
    private TurretEncoderTracker turretTracker;
    private State state = State.DONE;
    private boolean turretZeroed;
    private boolean encoderValid;
    private double encoderVoltage = Double.NaN;
    private double currentTurretAngle;
    private double previousTurretAngle;
    private double turretError;
    private double turretPower;
    private String result = "";

    @Override
    public void init() {
        robot = new System();
        robot.motorSetup(hardwareMap, robot.motorConfigs);
        robot.servoSetup(hardwareMap, robot.servoConfigs);
        robot.setDirection(robot.motorReverses);
        robot.setEncoder(robot.motorEncodes);
        stopMechanisms();
        setFlowersUp();

        turretEncoder = hardwareMap.get(AnalogInput.class, TURRET_ENCODER_NAME);
        encoderVoltage = turretEncoder.getVoltage();
        turretTracker = new TurretEncoderTracker(encoderVoltage);
        encoderValid = isEncoderVoltageValid(encoderVoltage);
        if (encoderValid) {
            turretTracker.setCurrentAngle(INIT_TURRET_ANGLE_RAD);
            turretZeroed = true;
        }

        ForesightConfig foresightConfig = createForesightConfig();
        follower = new Follower(
                new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                new Mecanum(hardwareMap, Constants.drivetrainConfig),
                new Foresight(foresightConfig)
        );
        follower.setPose(START_POSE);
        path = line(START_POSE, END_POSE).linear(START_POSE, END_POSE);

        telemetry.addLine("AutoMoveBlue1 ready");
        telemetry.addLine("Keep pollen turret physically at +90 deg during INIT");
        telemetry.addLine("After Start it turns to 0 deg before moving");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        setFlowersUp();
        encoderVoltage = turretEncoder.getVoltage();
        encoderValid = isEncoderVoltageValid(encoderVoltage);
        if (encoderValid) {
            turretTracker.update(encoderVoltage);
            turretTracker.setCurrentAngle(INIT_TURRET_ANGLE_RAD);
            currentTurretAngle = INIT_TURRET_ANGLE_RAD;
            turretZeroed = true;
        }
        robot.pollenTurret.setPower(0.0);

        telemetry.addData("Turret", "%.1f deg", Math.toDegrees(currentTurretAngle));
        telemetry.addData("Encoder", "%.4f V (%s)",
                encoderVoltage, encoderValid ? "valid" : "INVALID");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(START_POSE);
        encoderVoltage = turretEncoder.getVoltage();
        encoderValid = isEncoderVoltageValid(encoderVoltage);
        if (encoderValid) {
            turretTracker.update(encoderVoltage);
            currentTurretAngle = turretTracker.getTurretAngle();
            previousTurretAngle = currentTurretAngle;
        }
        turretLoopTimer.reset();
        follower.hold(START_POSE);
        setState(State.ZEROING_TURRET);
    }

    @Override
    public void loop() {
        setFlowersUp();
        follower.update();
        holdTurretAtZero();

        switch (state) {
            case ZEROING_TURRET:
                if (encoderValid
                        && turretZeroed
                        && Math.abs(turretError) <= TURRET_TOLERANCE_RAD) {
                    follower.follow(path);
                    setState(State.MOVING);
                } else if (stateTimer.seconds() >= TURRET_STARTUP_TIMEOUT_SECONDS) {
                    finish("Turret failed to reach 0 deg");
                }
                break;

            case MOVING:
                if (!follower.isBusy()) {
                    follower.hold(END_POSE);
                    setState(State.SETTLING);
                } else if (stateTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
                    finish("Path timed out");
                }
                break;

            case SETTLING:
                if (isAtEndPose()) {
                    finish("Complete");
                } else if (stateTimer.seconds() >= SETTLE_TIMEOUT_SECONDS) {
                    finish("Endpoint settle timed out");
                }
                break;

            case DONE:
                break;
        }

        Pose pose = follower.pose();
        telemetry.addData("State", state);
        telemetry.addData("Pose", "x %.2f, y %.2f, h %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Turret", "target 0.0, current %.1f, error %.1f deg",
                Math.toDegrees(currentTurretAngle),
                Math.toDegrees(turretError));
        telemetry.addData("Turret power", "%.3f", turretPower);
        telemetry.addData("Turret ready", encoderValid
                && turretZeroed
                && Math.abs(turretError) <= TURRET_TOLERANCE_RAD);
        if (!result.isEmpty()) {
            telemetry.addData("Result", result);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        stopAll();
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
    }

    private void holdTurretAtZero() {
        encoderVoltage = turretEncoder.getVoltage();
        encoderValid = isEncoderVoltageValid(encoderVoltage);
        if (encoderValid) {
            turretTracker.update(encoderVoltage);
            currentTurretAngle = turretTracker.getTurretAngle();
        }

        double deltaTime = Math.max(turretLoopTimer.seconds(), 0.001);
        turretLoopTimer.reset();
        double turretVelocity = (currentTurretAngle - previousTurretAngle) / deltaTime;
        previousTurretAngle = currentTurretAngle;
        turretError = -currentTurretAngle;
        turretPower = 0.0;

        if (encoderValid
                && turretZeroed
                && Math.abs(turretError) > TURRET_TOLERANCE_RAD) {
            turretPower = TURRET_KP * turretError
                    - TURRET_KD * turretVelocity
                    + Math.copySign(TURRET_KS, turretError);
            turretPower = Range.clip(
                    turretPower,
                    -MAX_TURRET_POWER,
                    MAX_TURRET_POWER
            );
            turretPower = applyTurretLimits(turretPower, currentTurretAngle);
        }
        robot.pollenTurret.setPower(TURRET_POWER_SIGN * turretPower);
    }

    private boolean isAtEndPose() {
        Pose pose = follower.pose();
        double positionError = Math.hypot(END_POSE.x() - pose.x(), END_POSE.y() - pose.y());
        double headingError = Math.abs(wrapRadians(END_POSE.heading() - pose.heading()));
        return positionError <= POSITION_TOLERANCE_IN
                && headingError <= HEADING_TOLERANCE_RAD;
    }

    private void finish(String reason) {
        result = reason;
        stopAll();
        state = State.DONE;
        requestOpModeStop();
    }

    private void stopMechanisms() {
        robot.cancelShootingSequence();
        robot.stopCollect();
        robot.stopShooter();
        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);
        robot.setPollenGate(1.0);
        robot.setNectarGate(1.0);
    }

    private void setFlowersUp() {
        robot.flowerL.setPosition(1.0 - FLOWERS_UP_POSITION);
        robot.flowerR.setPosition(FLOWERS_UP_POSITION);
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
        double span = ENCODER_MAX_VOLTAGE - ENCODER_MIN_VOLTAGE;
        if (!Double.isFinite(voltage) || span <= 0.0) {
            return 0.0;
        }
        return Range.clip((voltage - ENCODER_MIN_VOLTAGE) / span, 0.0, 1.0);
    }

    private static boolean isEncoderVoltageValid(double voltage) {
        return Double.isFinite(voltage)
                && voltage >= ENCODER_MIN_VOLTAGE - ENCODER_VALID_MARGIN_VOLTAGE
                && voltage <= ENCODER_MAX_VOLTAGE + ENCODER_VALID_MARGIN_VOLTAGE;
    }

    private static double applyTurretLimits(double power, double angle) {
        if ((angle <= SOFT_MIN_TURRET_ANGLE_RAD && power < 0.0)
                || (angle >= SOFT_MAX_TURRET_ANGLE_RAD && power > 0.0)) {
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
            c.maxPathSpeed.set(0.60);
        });
    }
}


