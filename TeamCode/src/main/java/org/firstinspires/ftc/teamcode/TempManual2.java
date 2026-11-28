package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class TempManual2 extends LinearOpMode {

    private static final double POLLEN_KS = 0.11;
    private static final double POLLEN_KV = 0.00055;
    private static final double POLLEN_KP = 0.006;

    private static final double START_X_IN = 86.3;
    private static final double START_Y_IN = 132.6;
    private static final double START_HEADING_RAD = Math.toRadians(270);

    private static final double SHOOTER_FORWARD_OFFSET_IN = -3.21374;
    private static final double SHOOTER_LEFT_OFFSET_IN = 0;
    private static final double SHOOTER_EXIT_HEIGHT_IN = 13.59496063;

    // Temporary swapped field setup: track the red, audience-side CELL.
    private static final double TARGET_X_IN = 57.8;
    private static final double TARGET_Y_IN = 84;
    private static final double TARGET_HEIGHT_IN = 59.55; //59.55

    private static final double DRIVEN_WHEEL_DIAMETER_IN = 72.0 / 25.4;
    private static final double DRIVEN_WHEEL_RPM = 1457;
    private static final double POLLEN_EXIT_SPEED_EFFICIENCY_STEP = 0.001;
    private static final double ANGLE_TPS_ERROR_DEADBAND = 20.0;
    private static final double GRAVITY_IN_PER_SEC_SQUARED = 386.09;

    private static final double MIN_MECHANISM_ANGLE_DEG = 12.2;
    private static final double MAX_MECHANISM_ANGLE_DEG = 27.2;
    private static final double MIN_LAUNCH_ANGLE_DEG = 62.8;
    private static final double MAX_LAUNCH_ANGLE_DEG = 77.8;
    private static final double MIN_POS = 1.0;
    private static final double MAX_POS = 0.0;

    private System robot;
    private PinpointLocalizer localizer;
    private boolean isCounting = false;
//    private boolean isFlowerUp = true;
//    private boolean currentA = true;
//    private boolean lastA = true;

    private boolean isPollenGateOpen = false;
    private boolean currentB = true;
    private boolean lastB = true;
    private boolean lastRT = true;
    private boolean currentRT = true;
    private boolean lastLT = true;
    private boolean currentLT = true;
    private boolean isShooting = false;
//    private double shooterPower = 0.35;
    private double shooterVelocity = System.pollenRpmToTps(DRIVEN_WHEEL_RPM);
    // 1 RPM = 28 ticks / 60 seconds = 0.4667 TPS for the goBILDA 5000 Series motor.
    private double collectionPower = 0.9;
    private double pollenAnglePosition = 0.5;
    private double pollenExitSpeedEfficiency = 0.99;
    private double manualPower = 0.0;
    private double batteryVoltage;

    // Intake reverse timing
    @Override
    public void runOpMode() throws InterruptedException {
        robot = new System();
        robot.motorSetup(hardwareMap, robot.motorConfigs);
        robot.servoSetup(hardwareMap, robot.servoConfigs);

        robot.setDirection(robot.motorReverses);
        robot.setEncoder(robot.motorEncodes);

        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));

        // We calculate the flywheel power ourselves, so do not use the SDK's
        // built-in RUN_USING_ENCODER velocity controller for this motor.
        robot.pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // IMU
        robot.imuSetup(hardwareMap, robot.imuConfig, RevHubOrientationOnRobot.LogoFacingDirection.FORWARD, RevHubOrientationOnRobot.UsbFacingDirection.UP);

//        robot.setPollenShooterPositionPIDF(5);

        ElapsedTime timer = new ElapsedTime();

        waitForStart();
        localizer.setPose(new Pose(START_X_IN, START_Y_IN, START_HEADING_RAD));
//        robot.setFlower(1);
        robot.setPollenGate(0.5);

        robot.imuResetYaw();
//        isFlowerUp = robot.flowerR.getPosition() >= 0.5;

        while (opModeIsActive()) {
            batteryVoltage = robot.getBatteryVoltage(hardwareMap);
            localizer.update();

            double actualShooterTps = robot.pollenShooter.getVelocity();
            double targetShooterSpeedTps = Math.abs(shooterVelocity);
            double actualShooterSpeedTps = Math.abs(actualShooterTps);
            double angleTpsError = targetShooterSpeedTps - actualShooterSpeedTps;
            boolean angleUsesActualSpeed = actualShooterSpeedTps > 0
                    && Math.abs(angleTpsError) > ANGLE_TPS_ERROR_DEADBAND;
            double angleMotorSpeedTps = angleUsesActualSpeed
                    ? actualShooterSpeedTps
                    : targetShooterSpeedTps;
            double modeledExitSpeed = getModeledPollenExitSpeed(angleMotorSpeedTps);
            double targetModeledExitSpeed = getModeledPollenExitSpeed(targetShooterSpeedTps);

            Pose robotPose = localizer.pose();
            double poseHeading = robotPose.heading();
            double headingCos = Math.cos(poseHeading);
            double headingSin = Math.sin(poseHeading);

            double shooterX = robotPose.x()
                    + SHOOTER_FORWARD_OFFSET_IN * headingCos
                    - SHOOTER_LEFT_OFFSET_IN * headingSin;
            double shooterY = robotPose.y()
                    + SHOOTER_FORWARD_OFFSET_IN * headingSin
                    + SHOOTER_LEFT_OFFSET_IN * headingCos;

            double targetDeltaX = TARGET_X_IN - shooterX;
            double targetDeltaY = TARGET_Y_IN - shooterY;
            double targetDistance = Math.hypot(targetDeltaX, targetDeltaY);
            double targetHeightDifference = TARGET_HEIGHT_IN - SHOOTER_EXIT_HEIGHT_IN;

            double rawLaunchAngleDegrees = calculateLowLaunchAngleDegrees(
                    targetDistance,
                    targetHeightDifference,
                    modeledExitSpeed
            );
            double targetSpeedLaunchAngleDegrees = calculateLowLaunchAngleDegrees(
                    targetDistance,
                    targetHeightDifference,
                    targetModeledExitSpeed
            );
            double launchAngleDegrees = rawLaunchAngleDegrees;

            // Enforce the desired compensation direction even when the projectile
            // equation is below its reachable-speed limit:
            // slower motor -> higher angle, faster motor -> lower angle.
            if (angleUsesActualSpeed
                    && Double.isFinite(rawLaunchAngleDegrees)
                    && Double.isFinite(targetSpeedLaunchAngleDegrees)) {
                double correctionMagnitude = Math.abs(
                        rawLaunchAngleDegrees - targetSpeedLaunchAngleDegrees
                );
                launchAngleDegrees = angleTpsError > 0
                        ? targetSpeedLaunchAngleDegrees + correctionMagnitude
                        : targetSpeedLaunchAngleDegrees - correctionMagnitude;
            }
            boolean ballisticSolutionReachable = hasBallisticSolution(
                    targetDistance,
                    targetHeightDifference,
                    modeledExitSpeed
            );
            double mechanismAngleDegrees = Double.isNaN(launchAngleDegrees)
                    ? Double.NaN
                    : launchAngleToMechanismAngle(launchAngleDegrees);
            boolean angleInRange = !Double.isNaN(mechanismAngleDegrees)
                    && mechanismAngleDegrees >= MIN_MECHANISM_ANGLE_DEG
                    && mechanismAngleDegrees <= MAX_MECHANISM_ANGLE_DEG;

            if (!Double.isNaN(mechanismAngleDegrees)) {
                setAngle(mechanismAngleDegrees);
            }

            if (gamepad1.left_bumper) {
                robot.imuResetYaw();
            }


            double heading = robot.getHeading();

            // ----- DRIVETRAIN (Field-Centric) -----
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x * 0.8;

            if (Math.abs(y) > 0.01 || Math.abs(x) > 0.01 || Math.abs(rx) > 0.01) {

                double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
                double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

                double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

                robot.drive((rotY + rotX + rx) / denominator,
                        (rotY - rotX - rx) / denominator,
                        (rotY - rotX + rx) / denominator,
                        (rotY + rotX - rx) / denominator);

            } else {
                robot.stopDrive();
            }

            //PollenAngle
            if(gamepad2.dpadUpWasPressed()) {
                pollenExitSpeedEfficiency = Range.clip(
                        pollenExitSpeedEfficiency + POLLEN_EXIT_SPEED_EFFICIENCY_STEP,
                        0.5,
                        1.0
                );
            }else if(gamepad2.dpadDownWasPressed()) {
                pollenExitSpeedEfficiency = Range.clip(
                        pollenExitSpeedEfficiency - POLLEN_EXIT_SPEED_EFFICIENCY_STEP,
                        0.5,
                        1.0
                );
            }

            robot.setPollenAngle(pollenAnglePosition);

            //intake & transfer
            boolean collecting = gamepad2.left_bumper;

            if (gamepad2.x && !isCounting) {
                timer.reset();
                isCounting = true;
            }

            if (isCounting && !gamepad2.x && timer.seconds() > 0.1) {
                isCounting = false;
            }

            if(gamepad2.dpadRightWasPressed()){
                collectionPower += collectionPower >= 1? 0 : 0.05;
            }
            else if(gamepad2.dpadLeftWasPressed()){
                collectionPower -= collectionPower <= 0? 0 : 0.05;
            }

            double intakePower = isCounting? -0.5 : (collecting ? collectionPower : 0);
            double transferPower = isCounting? -0.5 : (gamepad2.a || collecting ? collectionPower : 0);
            robot.intake(intakePower);
            robot.transfer(transferPower);

//            currentA = gamepad2.a;
//
//            if(currentA != lastA)
//            {
//                lastA = currentA;
//                if(!currentA) {
//                    robot.setFlower(isFlowerUp? 0 : 1);
//                    isFlowerUp = !isFlowerUp;
//                }
//            }

            //PollenGate
            currentB = gamepad2.b;

            if(currentB != lastB)
            {
                lastB = currentB;
                if(!currentB) {
                    robot.setPollenGate(isPollenGateOpen ? 0.5 : 1);
                    isPollenGateOpen = !isPollenGateOpen;
                }
            }

            //PollenShooter
            currentRT = gamepad2.right_trigger_pressed;

            if(currentRT != lastRT){
                lastRT = currentRT;
                if(!currentRT) {
//                    shooterPower = Math.min(1, shooterPower + 0.025);
                    shooterVelocity = Math.min(System.pollenRpmToTps(6000),
                            shooterVelocity + System.pollenRpmToTps(100));
                }
            }

            currentLT = gamepad2.left_trigger_pressed;

            if(currentLT != lastLT){
                lastLT = currentLT;
                if(!currentLT) {
//                    shooterPower = Math.max(0, shooterPower - 0.025);
                    shooterVelocity = Math.max(0,
                            shooterVelocity - System.pollenRpmToTps(100));
                }
            }

            if(gamepad2.rightBumperWasPressed())
            {
                isShooting = !isShooting;
            }

            double shooterErrorTps = shooterVelocity - actualShooterTps;
            double shooterFeedforward = 0;
            double shooterFeedback = 0;
            double shooterPower = 0;
            double voltageCompensation = 1;

            if(isShooting) {
                if (shooterVelocity == 0) {
                    shooterPower = manualPower;
                } else {
                    shooterFeedforward = POLLEN_KS * Math.signum(shooterVelocity)
                            + POLLEN_KV * shooterVelocity;
                    shooterFeedback = POLLEN_KP * (shooterVelocity - actualShooterTps);
                    shooterPower = shooterFeedforward + shooterFeedback;

                    if (batteryVoltage > 0 && Double.isFinite(batteryVoltage)) {
                        voltageCompensation = 12.0 / batteryVoltage;
                        shooterPower *= voltageCompensation;
                    }
                }

                shooterPower = Range.clip(shooterPower, 0, 1);
                robot.pollenShooter.setPower(shooterPower);
            } else {
                robot.pollenShooter.setPower(0);
            }

            double pollenGatePosition = robot.pollenGate.getPosition();
            telemetry.addData("Pollen Gate", pollenGatePosition >= 0.75 ? "Close" : "Open");
            telemetry.addData("Pollen Angle", pollenAnglePosition);
            telemetry.addData("Transfer Power", collectionPower);
//            telemetry.addData("Shooter Power", shooterPower);
            telemetry.addData("Shooter Target", "%.0f TPS / %.0f RPM",
                    shooterVelocity, System.pollenTpsToRpm(shooterVelocity));
            telemetry.addData("Shooter Actual", "%.0f TPS / %.0f RPM",
                    actualShooterTps, System.pollenTpsToRpm(actualShooterTps));
            telemetry.addData("Shooter Error", "%.0f TPS", shooterErrorTps);
            telemetry.addData("Shooter Power", "%.3f (FF %.3f + P %.3f)",
                    shooterPower, shooterFeedforward, shooterFeedback);
            telemetry.addData("Battery", "%.2f V (x%.3f)",
                    batteryVoltage, voltageCompensation);
            telemetry.addData("Pedro Pose", "X %.2f  Y %.2f  H %.1f deg",
                    robotPose.x(), robotPose.y(), Math.toDegrees(robotPose.heading()));
            telemetry.addData("Shooter Field Position", "X %.2f  Y %.2f  Z %.2f",
                    shooterX, shooterY, SHOOTER_EXIT_HEIGHT_IN);
            telemetry.addData("Tracked Target", "X %.2f  Y %.2f  Z %.2f",
                    TARGET_X_IN, TARGET_Y_IN, TARGET_HEIGHT_IN);
            telemetry.addData("Target Distance", "%.2f in", targetDistance);
            telemetry.addData("Pollen Speed Efficiency", "%.2f%%",
                    pollenExitSpeedEfficiency * 100.0);
            telemetry.addData("Angle Speed Source", angleUsesActualSpeed ? "ACTUAL" : "TARGET");
            telemetry.addData("Angle TPS Error", "%.1f TPS", angleTpsError);
            telemetry.addData("Angle Motor Speed", "%.0f TPS / %.0f RPM",
                    angleMotorSpeedTps, System.pollenTpsToRpm(angleMotorSpeedTps));
            telemetry.addData("Modeled Exit Speed", "%.2f in/s",
                    modeledExitSpeed);
            telemetry.addData("Raw Speed Launch Angle", Double.isNaN(rawLaunchAngleDegrees)
                    ? "UNREACHABLE" : String.format("%.2f deg", rawLaunchAngleDegrees));
            telemetry.addData("Calculated Launch Angle", Double.isNaN(launchAngleDegrees)
                    ? "UNREACHABLE" : String.format("%.2f deg", launchAngleDegrees));
            telemetry.addData("Calculated Mechanism Angle", Double.isNaN(mechanismAngleDegrees)
                    ? "UNREACHABLE" : String.format("%.2f deg", mechanismAngleDegrees));
            telemetry.addData("Ballistic Solution", ballisticSolutionReachable
                    ? "EXACT" : "TOO SLOW - BEST POSSIBLE");
            telemetry.addData("Angle In Range", angleInRange);
            telemetry.update();
        }
    }

    private double calculateLowLaunchAngleDegrees(
            double distance,
            double heightDifference,
            double modeledExitSpeed
    ) {
        if (distance <= 0 || modeledExitSpeed <= 0 || !Double.isFinite(modeledExitSpeed)) {
            return Double.NaN;
        }

        double speedSquared = modeledExitSpeed * modeledExitSpeed;
        double discriminant = speedSquared * speedSquared
                - GRAVITY_IN_PER_SEC_SQUARED
                * (GRAVITY_IN_PER_SEC_SQUARED * distance * distance
                + 2 * heightDifference * speedSquared);

        double angleRadians = Math.atan(
                (speedSquared - Math.sqrt(Math.max(0, discriminant)))
                        / (GRAVITY_IN_PER_SEC_SQUARED * distance)
        );
        return Math.toDegrees(angleRadians);
    }

    private boolean hasBallisticSolution(
            double distance,
            double heightDifference,
            double modeledExitSpeed
    ) {
        if (distance <= 0 || modeledExitSpeed <= 0 || !Double.isFinite(modeledExitSpeed)) {
            return false;
        }

        double speedSquared = modeledExitSpeed * modeledExitSpeed;
        double discriminant = speedSquared * speedSquared
                - GRAVITY_IN_PER_SEC_SQUARED
                * (GRAVITY_IN_PER_SEC_SQUARED * distance * distance
                + 2 * heightDifference * speedSquared);
        return discriminant >= 0;
    }

    private double getModeledPollenExitSpeed(double shooterSpeedTps) {
        double shooterRpm = Math.abs(System.pollenTpsToRpm(shooterSpeedTps));
        return Math.PI * DRIVEN_WHEEL_DIAMETER_IN * shooterRpm / 60.0
                * pollenExitSpeedEfficiency;
    }

    private double launchAngleToMechanismAngle(double launchAngleDegrees) {
        double launchFraction = (launchAngleDegrees - MIN_LAUNCH_ANGLE_DEG)
                / (MAX_LAUNCH_ANGLE_DEG - MIN_LAUNCH_ANGLE_DEG);

        return MIN_MECHANISM_ANGLE_DEG
                + launchFraction
                * (MAX_MECHANISM_ANGLE_DEG - MIN_MECHANISM_ANGLE_DEG);
    }

    private void setAngle(double mechanismAngleDegrees) {
        if (Double.isNaN(MIN_POS) || Double.isNaN(MAX_POS)) {
            return;
        }

        double clippedAngle = Range.clip(
                mechanismAngleDegrees,
                MIN_MECHANISM_ANGLE_DEG,
                MAX_MECHANISM_ANGLE_DEG
        );
        double angleFraction = (clippedAngle - MIN_MECHANISM_ANGLE_DEG)
                / (MAX_MECHANISM_ANGLE_DEG - MIN_MECHANISM_ANGLE_DEG);
        double servoPosition = MIN_POS + angleFraction * (MAX_POS - MIN_POS);

        pollenAnglePosition = Range.clip(servoPosition, 0, 1);
        robot.setPollenAngle(pollenAnglePosition);
    }
}
