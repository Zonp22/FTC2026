package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class TempManual extends LinearOpMode {

    private DcMotor intake, transfer, pollenshooter, nectarshooter;
    private DcMotor lf, rf, lr, rr;
    private Servo pollenturret, pollenangle, pollengate;
    private IMU imu;
    boolean shooting = false;
    boolean shootingShort = false;
    double startTime = 0;
    double timeCount = 0;

    private boolean isShooting;

    // Intake reverse timing
    @Override
    public void runOpMode() throws InterruptedException {

        // Hardware map
        lf = hardwareMap.get(DcMotor.class, "lf");
        rf = hardwareMap.get(DcMotor.class, "rf");
        lr = hardwareMap.get(DcMotor.class, "lr");
        rr = hardwareMap.get(DcMotor.class, "rr");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        pollenshooter = hardwareMap.get(DcMotor.class, "pollenshooter");
        nectarshooter = hardwareMap.get(DcMotor.class, "nectarshooter");
        pollenturret = hardwareMap.get(Servo.class, "pollenturret");
        pollenangle = hardwareMap.get(Servo.class, "pollenangle");
        pollengate = hardwareMap.get(Servo.class, "pollengate");


        intake.setDirection(DcMotor.Direction.REVERSE);
        transfer.setDirection(DcMotor.Direction.REVERSE);
        lf.setDirection(DcMotor.Direction.REVERSE);
        lr.setDirection(DcMotor.Direction.REVERSE);

        //        lf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //        rf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //        lr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //        rr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters params = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );
        imu.initialize(params);


        waitForStart();



        imu.resetYaw();

        while (opModeIsActive()) {

            if (gamepad2.left_bumper) {
                gate(1);
            }
            if (gamepad2.right_bumper) {
                gate(2);
            }

            if (gamepad2.x) {
                pollenshooter.setPower(0.62);
                isShooting = true;
            }
            if (gamepad2.a) {
                pollenshooter.setPower(0);
                isShooting = false;
            }

            if (gamepad1.left_bumper) {
                imu.resetYaw();
            }

//            handleShootingSequences();


            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // ----- DRIVETRAIN (Field-Centric) -----
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x * 0.8;

            if (Math.abs(y) > 0.01 || Math.abs(x) > 0.01 || Math.abs(rx) > 0.01) {

                double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
                double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

                double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

                lf.setPower((rotY + rotX + rx) / denominator);
                lr.setPower((rotY - rotX + rx) / denominator);
                rf.setPower((rotY - rotX - rx) / denominator);
                rr.setPower((rotY + rotX - rx) / denominator);

            } else {
                lf.setPower(0);
                lr.setPower(0);
                rf.setPower(0);
                rr.setPower(0);
            }

            double intakePower = -gamepad2.left_stick_y;

            if (Math.abs(intakePower) > 0.1 && !isShooting) {
                intake.setPower(intakePower);
                transfer.setPower(intakePower);
            }
            else if(Math.abs(intakePower) > 0.1 && isShooting){
                intake.setPower(0.8 * intakePower);
                transfer.setPower(0.8 * intakePower);
            } else {
                intake.setPower(0);
                transfer.setPower(0);
            }


        }

    }
//    private void handleShootingSequences() {
//        updateTimer();
//
//        if (gamepad2.a && !shooting && !shootingShort) {
//            shooting = true;
//            startSequence();
//        }
//
//        if (gamepad2.y && !shooting && !shootingShort) {
//            shootingShort = true;
//            startSequence();
//        }
//
//        if (shooting) {
//            if (timeCount <= 1) {
//                gate(2);
//                Intake(1);
//            } else if (timeCount <= 1.2) {
//                gate(1);
//            } else {
//                Intake(2);
//                shooting = false;
//            }
//        }
//    }

    private void startSequence() {
        startTime = getRuntime();
    }

    private void updateTimer() {
        timeCount = getRuntime() - startTime;
    }

    private void gate(int state) {
        pollengate.setPosition(state == 1 ? 1 : 0.5); //0 close 1 open
    }
    private void angle(int state) {
        pollenangle.setPosition(state == 1 ? 0.5 : 0.4); //0 close 1 open
    }
    private void Intake(int state) {
        intake.setPower(state == 1 ? 0.8 : 0);
    }
}

//addfundum addtooddum addfunlor pichaitoodmen