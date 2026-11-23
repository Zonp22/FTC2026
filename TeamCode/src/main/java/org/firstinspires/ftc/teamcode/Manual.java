package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import org.firstinspires.ftc.teamcode.System;

@TeleOp(name="manual")
public class Manual extends LinearOpMode {

    private System robot;
    private boolean isFlowerUp;
    private boolean lastA;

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

        waitForStart();

        robot.imuResetYaw();
        isFlowerUp = robot.flowerR.getPosition() >= 0.5;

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
                        (rotY - rotX + rx) / denominator,
                        (rotY - rotX - rx) / denominator,
                        (rotY + rotX - rx) / denominator);

            } else {
                robot.stopDrive();
            }

            double intakePower = -gamepad2.left_stick_y;

            if (Math.abs(intakePower) > 0.1) {
                robot.collect(intakePower);
            } else {
                robot.stopCollect();
            }

            if(gamepad2.a != lastA)
            {
                lastA = gamepad2.a;
                robot.setFlower(isFlowerUp? 0 : 1);
                isFlowerUp = !isFlowerUp;
            }
        }
    }
}