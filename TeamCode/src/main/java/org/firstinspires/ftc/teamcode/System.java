package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

public class System
{
    public List<String> motorConfigs = List.of("lf", "rf", "lr", "rr",
                                                "transfer", "intake", "pollenshooter", "nectarshooter");
    public List<Boolean> motorReverses = List.of(true, false, true, false, true, true, false, false);
    public List<String> servoConfigs = List.of("flowerR", "flowerL", "pollengate", "nectargate",
                                                "pollenturret", "nectarturret", "pollenangle", "nectarangle");
    public String imuConfig = "imu";

    public DcMotor transfer, intake, pollenShooter, nectarShooter, lf, rf, lr, rr;
    public Servo flowerR, flowerL, pollenGate, nectarGate, pollenAngle, nectarAngle;
    public CRServo pollenTurret, nectarTurret;
    public IMU imu;
    public IMU.Parameters params;

    //Motors
    public void motorSetup(HardwareMap hardwareMap, List<String> configs)
    {
        lf = hardwareMap.get(DcMotor.class, configs.get(0));
        rf = hardwareMap.get(DcMotor.class, configs.get(1));
        lr = hardwareMap.get(DcMotor.class, configs.get(2));
        rr = hardwareMap.get(DcMotor.class, configs.get(3));
        transfer = hardwareMap.get(DcMotor.class, configs.get(4));
        intake = hardwareMap.get(DcMotor.class, configs.get(5));
        pollenShooter = hardwareMap.get(DcMotor.class, configs.get(6));
        nectarShooter = hardwareMap.get(DcMotor.class, configs.get(7));
    }

    public void setDirection(List<Boolean> reverses){
        lf.setDirection(reverses.get(0)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        rf.setDirection(reverses.get(1)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        lr.setDirection(reverses.get(2)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        rr.setDirection(reverses.get(3)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        transfer.setDirection(reverses.get(4)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        intake.setDirection(reverses.get(5)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        pollenShooter.setDirection(reverses.get(6)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        nectarShooter.setDirection(reverses.get(7)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
    }

    public void drive(double lfPower, double rfPower, double lrPower, double rrPower){
        lf.setPower(lfPower);
        rf.setPower(rfPower);
        lr.setPower(lrPower);
        rr.setPower(rrPower);
    }

    public void stopDrive()
    {
        lf.setPower(0);
        rf.setPower(0);
        lr.setPower(0);
        rr.setPower(0);
    }

    public void intake(double power){ intake.setPower(power);}
    public void stopIntake(){intake.setPower(0);}

    public void transfer(double power){transfer.setPower(power);}
    public void stopTransfer(){transfer.setPower(0);}

    public void collect(double power){
        intake.setPower(power);
        transfer.setPower(power);
    }
    public void stopCollect(){
        intake.setPower(0);
        transfer.setPower(0);
    }

    public void pollenShooter(double power){pollenShooter.setPower(power);}
    public void stopPollenShooter(){pollenShooter.setPower(0);}

    public void nectarShooter(double power){nectarShooter.setPower(power);}
    public void stopNectarShooter(){nectarShooter.setPower(0);}

    public void shooter(double power){
        pollenShooter.setPower(power);
        nectarShooter.setPower(power);
    }
    public void stopShooter(){
        pollenShooter.setPower(0);
        nectarShooter.setPower(0);
    }



    //Servos
    public void servoSetup(HardwareMap hardwareMap, List<String> configs){
        flowerR = hardwareMap.get(Servo.class, configs.get(0));
        flowerL = hardwareMap.get(Servo.class, configs.get(1));
        pollenGate = hardwareMap.get(Servo.class, configs.get(2));
        nectarGate = hardwareMap.get(Servo.class, configs.get(3));
        pollenTurret = hardwareMap.get(CRServo.class, configs.get(4));
        nectarTurret = hardwareMap.get(CRServo.class, configs.get(5));
        pollenAngle = hardwareMap.get(Servo.class, configs.get(6));
        nectarAngle = hardwareMap.get(Servo.class, configs.get(7));
    }

    public void setFlower(double position){
        flowerR.setPosition(position);
        flowerL.setPosition(position);
    }

    public void setPollenGate(double position){pollenGate.setPosition(position);}
    public void setNectarGate(double position){nectarGate.setPosition(position);}

    public void setPollenAngle(double position){pollenAngle.setPosition(position);}
    public void setNectarAngle(double position){nectarAngle.setPosition(position);}



    //IMU
    public void imuSetup(HardwareMap hardwareMap, String config,
                         RevHubOrientationOnRobot.LogoFacingDirection logoDirection,
                         RevHubOrientationOnRobot.UsbFacingDirection usbDirection){
        imu = hardwareMap.get(IMU.class, config);
        params = new IMU.Parameters(
                new RevHubOrientationOnRobot(logoDirection, usbDirection)
        );
        imu.initialize(params);
    }

    public void imuResetYaw(){imu.resetYaw();}

    public double getHeading(){return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);}
}
