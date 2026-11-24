package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp
public class Manual extends LinearOpMode {

    private System robot;
    private boolean isCounting = false;
//    private boolean isFlowerUp = true;
//    private boolean currentA = true;
//    private boolean lastA = true;

    private boolean isPollenGateClose = false;
    private boolean currentB = true;
    private boolean lastB = true;
    private double shooterPower = 0.62;
    private double intakePower = 0.8;

    // Intake reverse timing
    @Override
    public void runOpMode() throws InterruptedException {
        robot = new System();
        robot.motorSetup(hardwareMap, robot.motorConfigs);
        robot.servoSetup(hardwareMap, robot.servoConfigs);

        robot.setDirection(robot.motorReverses);

//        lf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        rf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        lr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        rr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // IMU
        robot.imuSetup(hardwareMap, robot.imuConfig, RevHubOrientationOnRobot.LogoFacingDirection.FORWARD, RevHubOrientationOnRobot.UsbFacingDirection.UP);

        ElapsedTime timer = new ElapsedTime();

        waitForStart();
//        robot.setFlower(1);
        robot.setPollenGate(0.5);

        robot.imuResetYaw();
//        isFlowerUp = robot.flowerR.getPosition() >= 0.5;

        while (opModeIsActive()) {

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

            //intake
            boolean collecting = gamepad2.left_bumper;

            //transfer
            if (gamepad2.x && !isCounting) {
                timer.reset();
                isCounting = true;
            }

            if (isCounting && !gamepad2.x && timer.seconds() > 0.1) {
                isCounting = false;
            }

            double currentIntakePower = isCounting? -0.5 : (collecting ? intakePower : 0);
            double transferPower = isCounting? -0.5 : (gamepad2.a || collecting ? intakePower : 0);
            robot.intake(currentIntakePower);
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
                    robot.setPollenGate(isPollenGateClose? 0.5 : 1);
                    isPollenGateClose = !isPollenGateClose;
                }
            }

            //PollenShooter
            if(gamepad2.right_bumper) {
                robot.pollenShooter(shooterPower);
            } else {
                robot.stopPollenShooter();
            }

            double pollenGatePosition = robot.pollenGate.getPosition();
            telemetry.addData("Pollen Gate", pollenGatePosition >= 0.75 ? "Open" : "Closed");
            telemetry.update();
        }
    }
}
