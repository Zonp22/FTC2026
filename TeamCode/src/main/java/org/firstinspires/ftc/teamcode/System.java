package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

public class System
{
    public List<String> motorConfigs = List.of("lf", "rf", "lr", "rr", "transfer", "intake", "pollenshooter", "nectarshooter");
    public List<Boolean> motorReverses = List.of(true, false, true, false, true, true, false, false);
    public String imuConfig = "imu";

    private DcMotor transfer, intake, pollenShooter, nectarShooter, lf, rf, lr, rr;
    private IMU imu;
    private IMU.Parameters params;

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

    public void drive(double lfPower, double rfPower, double lbPower, double rbPower){
        lf.setPower(lfPower);
        rf.setPower(rfPower);
        lr.setPower(lbPower);
        rr.setPower(rbPower);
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