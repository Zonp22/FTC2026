package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp
public class Manual2 extends LinearOpMode {

//    private static final double POLLEN_KS = 0.1;
//    private static final double POLLEN_KV = 0.00064;
//    private static final double POLLEN_KP = 0.012;

    private System robot;
    private boolean isCounting = false;
    private boolean isFlowerUp = true;
    private boolean currentA = true;
    private boolean lastA = true;

    private boolean isPollenGateOpen = false;
    private boolean currentB = true;
    private boolean lastB = true;
    private boolean lastRT = true;
    private boolean currentRT = true;
    private boolean lastLT = true;
    private boolean currentLT = true;
    private boolean isShooting = false;
    //    private double shooterPower = 0.35;
    private double shooterVelocity = System.pollenRpmToTps(2100);
    // 1 RPM = 28 ticks / 60 seconds = 0.4667 TPS for the goBILDA 5000 Series motor.
    private double collectionPower = 0.9;
//    private double pollenAnglePosition = 0.5;
    private double manualPower = 0.0;
    private double voltage;

    // Intake reverse timing
    @Override
    public void runOpMode() throws InterruptedException {
        robot = new System();
        robot.motorSetup(hardwareMap, robot.motorConfigs);
        robot.servoSetup(hardwareMap, robot.servoConfigs);

        robot.setDirection(robot.motorReverses);
        robot.setEncoder(robot.motorEncodes);

        // We calculate the flywheel power ourselves, so do not use the SDK's
        // built-in RUN_USING_ENCODER velocity controller for this motor.
        robot.pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // IMU
        robot.imuSetup(hardwareMap, robot.imuConfig, RevHubOrientationOnRobot.LogoFacingDirection.FORWARD, RevHubOrientationOnRobot.UsbFacingDirection.UP);

//        robot.setPollenShooterPositionPIDF(5);

        ElapsedTime timer = new ElapsedTime();

        waitForStart();
        robot.setFlower(1);
        robot.setPollenGate(0.5);

        robot.imuResetYaw();
        isFlowerUp = robot.flowerR.getPosition() > 0.75;

        while (opModeIsActive()) {
            voltage = robot.getBatteryVoltage(hardwareMap);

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
//            if(gamepad2.dpadUpWasPressed()) {
//                pollenAnglePosition = Range.clip(pollenAnglePosition + 0.005, 0, 1);
//            }else if(gamepad2.dpadDownWasPressed()) {
//                pollenAnglePosition = Range.clip(pollenAnglePosition - 0.005, 0, 1);
//            }
//
//            robot.setPollenAngle(pollenAnglePosition);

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

            currentA = gamepad2.a;

            if(currentA != lastA)
            {
                lastA = currentA;
                if(!currentA) {
                    robot.setFlower(isFlowerUp? 0.5 : 1);
                    isFlowerUp = !isFlowerUp;
                }
            }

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
                            shooterVelocity + System.pollenRpmToTps(150));
                }
            }

            currentLT = gamepad2.left_trigger_pressed;

            if(currentLT != lastLT){
                lastLT = currentLT;
                if(!currentLT) {
//                    shooterPower = Math.max(0, shooterPower - 0.025);
                    shooterVelocity = Math.max(0,
                            shooterVelocity - System.pollenRpmToTps(150));
                }
            }

            if(gamepad2.rightBumperWasPressed())
            {
                isShooting = !isShooting;
            }

            double actualShooterTps = robot.pollenShooter.getVelocity();
            double shooterErrorTps = shooterVelocity - actualShooterTps;
            double shooterFeedforward = 0;
            double shooterFeedback = 0;
            double shooterPower = 0;
            double voltageCompensation = 1;

            if(isShooting) {
                robot.pollenShooter(shooterVelocity);
//                if (shooterVelocity == 0) {
//                    shooterPower = manualPower;
//                } else {
//                    shooterFeedforward = POLLEN_KS * Math.signum(shooterVelocity)
//                            + POLLEN_KV * shooterVelocity;
//                    shooterFeedback = POLLEN_KP * (shooterVelocity - actualShooterTps);
//                    shooterPower = shooterFeedforward + shooterFeedback;
//
//                    if (voltage > 0 && Double.isFinite(voltage)) {
//                        voltageCompensation = 12.0 / voltage;
//                        shooterPower *= voltageCompensation;
//                    }
//                }
//
//                shooterPower = Range.clip(shooterPower, 0, 1);
//                robot.pollenShooter.setPower(shooterPower);
            } else {
                robot.pollenShooter(0);
            }

            double pollenGatePosition = robot.pollenGate.getPosition();
            telemetry.addData("Pollen Gate", pollenGatePosition >= 0.75 ? "Close" : "Open");
//            telemetry.addData("Pollen Angle", pollenAnglePosition);
            telemetry.addData("Transfer Power", collectionPower);
            telemetry.addData("Flower", isFlowerUp ? "Up" : "Down");
//            telemetry.addData("Shooter Power", shooterPower);
            telemetry.addData("Shooter Target", "%.0f TPS / %.0f RPM",
                    shooterVelocity, System.pollenTpsToRpm(shooterVelocity));
            telemetry.addData("Shooter Actual", "%.0f TPS / %.0f RPM",
                    actualShooterTps, System.pollenTpsToRpm(actualShooterTps));
            telemetry.addData("Shooter Error", "%.0f TPS", shooterErrorTps);
            telemetry.addData("Shooter Power", "%.3f (FF %.3f + P %.3f)",
                    shooterPower, shooterFeedforward, shooterFeedback);
            telemetry.addData("Battery", "%.2f V (x%.3f)",
                    voltage, voltageCompensation);
            telemetry.update();
        }
    }
}
