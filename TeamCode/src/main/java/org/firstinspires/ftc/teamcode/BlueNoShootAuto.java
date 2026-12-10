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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Blue No Shoot Auto", group = "Main")
public class BlueNoShootAuto extends OpMode {
    private static final double PATH_POWER = 0.65;
    private static final double START_DELAY_SECONDS = 3.0;
    private static final double PATH_TIMEOUT_SECONDS = 8.0;
    private static final double FIELD_SIZE_IN = 144.0;

    private static final double FLOWERS_UP_POSITION = 0.2;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPose;
    private final Pose endPose;
    private final ElapsedTime phaseTimer = new ElapsedTime();

    private Follower follower;
    private Path path;
    private boolean pathStarted;
    private boolean finished;
    private Servo flowerLeft;
    private Servo flowerRight;

    public BlueNoShootAuto() {
        this(false);
    }

    protected BlueNoShootAuto(boolean redAlliance) {
        startPose = alliancePose(133.4856, 8.6266, 90.0, redAlliance);
        endPose = alliancePose(132.859, 30.0, 90.0, redAlliance);
    }

    private Pose alliancePose(double x, double y, double headingDeg, boolean redAlliance) {
        if (redAlliance) {
            return poseFactory.of(FIELD_SIZE_IN - x, FIELD_SIZE_IN - y,
                    (headingDeg + 180.0) % 360.0);
        }
        return poseFactory.of(x, y, headingDeg);
    }

    @Override
    public void init() {
        flowerLeft = hardwareMap.get(Servo.class, "flowerL");
        flowerRight = hardwareMap.get(Servo.class, "flowerR");
        ForesightConfig config = createForesightConfig();
        follower = new Follower(
                new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                new Mecanum(hardwareMap, Constants.drivetrainConfig),
                new Foresight(config)
        );
        follower.setPose(startPose);
        path = line(startPose, endPose)
                .linear(startPose, endPose)
                .with(config.maxPathSpeed.at(PATH_POWER));

        telemetry.addData("Start pose", "x %.4f, y %.4f, h %.0f deg",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        setFlowersUp();
        follower.setPose(startPose);
        phaseTimer.reset();
    }

    @Override
    public void loop() {
        if (finished) {
            return;
        }
        if (!pathStarted) {
            double secondsRemaining = START_DELAY_SECONDS - phaseTimer.seconds();
            if (secondsRemaining > 0.0) {
                telemetry.addData("Driving starts in", "%.1f s", secondsRemaining);
                telemetry.update();
                return;
            }
            follower.follow(path);
            pathStarted = true;
            phaseTimer.reset();
        }
        follower.update();
        Pose pose = follower.pose();
        telemetry.addData("Pose", "x %.2f, y %.2f, h %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (!follower.isBusy()) {
            finish("Path complete");
        } else if (phaseTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
            finish("Path timed out");
        }
        telemetry.update();
    }

    private void finish(String result) {
        finished = true;
        follower.stop();
        telemetry.addData("Result", result);
        requestOpModeStop();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
        }
    }

    private void setFlowersUp() {
        flowerLeft.setPosition(1.0 - FLOWERS_UP_POSITION);
        flowerRight.setPosition(FLOWERS_UP_POSITION);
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
