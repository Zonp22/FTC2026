package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Pinpoint Position Tracker", group = "Testing")
public class PinpointPositionTracker extends LinearOpMode {

    private static final double START_X_IN = 55.95276;
    private static final double START_Y_IN = 7.2638;
    private static final double START_HEADING_RAD = Math.toRadians(90);

    @Override
    public void runOpMode() throws InterruptedException {
        PinpointLocalizer localizer = new PinpointLocalizer(
                hardwareMap,
                Constants.localizerConfig
        );
        Pose startPose = new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD);

        // Keep the robot stationary while the Pinpoint initializes.
        sleep(300);
        localizer.setPose(startPose);

        telemetry.addLine("Pinpoint Position Tracker ready");
        telemetry.addLine("This OpMode does not command any motors");
        telemetry.addLine("A: reset to the configured starting pose");
        telemetry.update();

        waitForStart();
        localizer.setPose(startPose);

        boolean lastA = false;

        while (opModeIsActive()) {
            boolean currentA = gamepad1.a;
            if (currentA && !lastA) {
                localizer.setPose(startPose);
            }
            lastA = currentA;

            localizer.update();
            Pose pose = localizer.pose();

            telemetry.addData("X", "%.4f in", pose.x());
            telemetry.addData("Y", "%.4f in", pose.y());
            telemetry.addData("Heading", "%.2f deg", Math.toDegrees(pose.heading()));
            telemetry.addData("Heading radians", "%.5f", pose.heading());
            telemetry.addData("Delta X from start", "%.4f in", pose.x() - START_X_IN);
            telemetry.addData("Delta Y from start", "%.4f in", pose.y() - START_Y_IN);
            telemetry.addLine("A: reset to starting pose");
            telemetry.update();

            idle();
        }
    }
}
