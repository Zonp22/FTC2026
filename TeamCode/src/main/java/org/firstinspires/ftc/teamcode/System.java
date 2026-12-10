package org.firstinspires.ftc.teamcode;



import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

public class System
{
    private static final double SHOOT_WARMUP_SECONDS = 0.0;
    private static final double SHOOT_FEED_SECONDS = 1.3;
    private static final double SHOOT_SEQUENCE_SECONDS =
            SHOOT_WARMUP_SECONDS + SHOOT_FEED_SECONDS;
    private static final double SHOOT_FEED_POWER = 0.9;
    private static final double POLLEN_GATE_OPEN_POSITION = 0.45;
    private static final double POLLEN_GATE_CLOSED_POSITION = 1.0;
    private static final double NECTAR_GATE_OPEN_POSITION = 0.0;
    private static final double NECTAR_GATE_CLOSED_POSITION = 1.0;

    public List<String> motorConfigs = List.of("lf", "rf", "lr", "rr",
                                                "transfer", "intake", "pollenshooter", "nectarshooter");
    public List<Boolean> motorReverses = List.of(true, false, true, false, true, true, false, false);
    public List<Boolean> motorEncodes = List.of(false, false, false, false, true, false, true, true);
    public List<String> servoConfigs = List.of("flowerR", "flowerL", "pollengate", "nectargate",
                                                "pollenturret", "nectarturret", "pollenangle", "nectarangle");
    public String imuConfig = "imu";

    public DcMotor transfer, intake, lf, rf, lr, rr;
    public DcMotorEx pollenShooter, nectarShooter;
    public Servo flowerR, flowerL, pollenGate, nectarGate, pollenAngle, nectarAngle;
    public CRServo pollenTurret, nectarTurret;
    public IMU imu;
    public IMU.Parameters params;

    private final ElapsedTime shootingSequenceTimer = new ElapsedTime();
    private boolean shootingSequenceActive = false;
    private boolean shootingSequenceStoppedThisLoop = false;
    private boolean shootingSequenceGatesClosed = true;

    //Motors
    public void motorSetup(HardwareMap hardwareMap, List<String> configs)
    {
        lf = hardwareMap.get(DcMotor.class, configs.get(0));
        rf = hardwareMap.get(DcMotor.class, configs.get(1));
        lr = hardwareMap.get(DcMotor.class, configs.get(2));
        rr = hardwareMap.get(DcMotor.class, configs.get(3));
        transfer = hardwareMap.get(DcMotor.class, configs.get(4));
        intake = hardwareMap.get(DcMotor.class, configs.get(5));
        pollenShooter = hardwareMap.get(DcMotorEx.class, configs.get(6));
        nectarShooter = hardwareMap.get(DcMotorEx.class, configs.get(7));
    }

    public void setDirection(List<Boolean> reverses){
        lf.setDirection(reverses.get(0)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        rf.setDirection(reverses.get(1)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        lr.setDirection(reverses.get(2)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        rr.setDirection(reverses.get(3)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        transfer.setDirection(reverses.get(4)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        intake.setDirection(reverses.get(5)? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        pollenShooter.setDirection(reverses.get(6)? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
        nectarShooter.setDirection(reverses.get(7)? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
    }

    public void setEncoder(List<Boolean> encode){
        lf.setMode(encode.get(0)? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rf.setMode(encode.get(1)? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lr.setMode(encode.get(2)? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rr.setMode(encode.get(3)? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(encode.get(4)? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(encode.get(5)? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pollenShooter.setMode(encode.get(6)? DcMotorEx.RunMode.RUN_USING_ENCODER : DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        nectarShooter.setMode(encode.get(7)? DcMotorEx.RunMode.RUN_USING_ENCODER : DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setPollenShooterPIDF(double p, double i, double d, double f) {
        pollenShooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, i, d, f)
        );
    }

//    public void setPollenShooterPositionPIDF(double p){
//        pollenShooter.setPositionPIDFCoefficients(p);
//    }

//    public void setNectarShooterPIDF(double p, double i, double d, double f) {
//        nectarShooter.setPIDFCoefficients(
//                DcMotor.RunMode.RUN_USING_ENCODER,
//                new PIDFCoefficients(p, i, d, f)
//        );
//    }

//    public void setTransferPIDF(double p, double i, double d, double f) {
//        transfer.setPIDFCoefficients(
//                DcMotor.RunMode.RUN_USING_ENCODER,
//                new PIDFCoefficients(p, i, d, f)
//        );
//    }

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

    public void updateShootingSequence() {
        shootingSequenceStoppedThisLoop = false;
        if (!shootingSequenceActive) {
            return;
        }

        double elapsedSeconds = shootingSequenceTimer.seconds();
        if (elapsedSeconds >= SHOOT_SEQUENCE_SECONDS) {
            stopShootingSequence(true);
        } else if (elapsedSeconds >= SHOOT_WARMUP_SECONDS) {
            setShootingSequenceGates(false);
            collect(SHOOT_FEED_POWER);
        } else {
            setShootingSequenceGates(true);
            stopCollect();
        }
    }

    public void toggleShootingSequence() {
        if (shootingSequenceActive) {
            stopShootingSequence(true);
        } else {
            shootingSequenceActive = true;
            shootingSequenceStoppedThisLoop = false;
            shootingSequenceTimer.reset();
            if (SHOOT_WARMUP_SECONDS <= 0.0) {
                setShootingSequenceGates(false);
                collect(SHOOT_FEED_POWER);
            } else {
                setShootingSequenceGates(true);
                stopCollect();
            }
        }
    }

    public void cancelShootingSequence() {
        stopShootingSequence(false);
    }

    public boolean isShootingSequenceActive() {
        return shootingSequenceActive;
    }

    public boolean shootingSequenceStoppedThisLoop() {
        return shootingSequenceStoppedThisLoop;
    }

    public boolean areShootingSequenceGatesClosed() {
        return shootingSequenceGatesClosed;
    }

    public double getShootingSequenceElapsedSeconds() {
        return shootingSequenceActive ? shootingSequenceTimer.seconds() : 0.0;
    }

    public double getShootingSequenceDurationSeconds() {
        return SHOOT_SEQUENCE_SECONDS;
    }

    private void stopShootingSequence(boolean stoppedThisLoop) {
        shootingSequenceActive = false;
        shootingSequenceStoppedThisLoop = stoppedThisLoop;
        setShootingSequenceGates(true);
        stopCollect();
    }

    private void setShootingSequenceGates(boolean closed) {
        setPollenGate(closed
                ? POLLEN_GATE_CLOSED_POSITION
                : POLLEN_GATE_OPEN_POSITION);
        setNectarGate(closed
                ? NECTAR_GATE_CLOSED_POSITION
                : NECTAR_GATE_OPEN_POSITION);
        shootingSequenceGatesClosed = closed;
    }

//    public static double transferTpsToRpm(double tps) {
//        return tps * 60.0 / 145.1;
//    }
//    public static double transferRpmToTps(double rpm) {
//        return rpm * 145.1 / 60.0;
//    }

    public void pollenShooter(double velocity){pollenShooter.setVelocity(velocity);}
//    public void pollenShooter(double power){pollenShooter.setPower(power);}
    public void stopPollenShooter(){pollenShooter.setVelocity(0);}
//    public void stopPollenShooter(){pollenShooter.setPower(0);}

    public void nectarShooter(double velocity){nectarShooter.setVelocity(velocity);}
    public void stopNectarShooter(){nectarShooter.setVelocity(0);}

//    public void shooter(double velocity){
//        pollenShooter.setVelocity(velocity);
//        nectarShooter.setVelocity(velocity);
//    }
    public void shooter(double power){
        pollenShooter.setPower(power);
        nectarShooter.setPower(power);
    }
    public void stopShooter(){
        pollenShooter.setPower(0);
        nectarShooter.setPower(0);
    }

    public static double pollenTpsToRpm(double tps) {
        return tps * 60.0 / 28.0;
    }
    public static double pollenRpmToTps(double rpm) {
        return rpm * 28.0 / 60.0;
    }
    public static double nectarTpsToRpm(double tps) {
        return tps * 60.0 / 28.0;
    }
    public static double nectarRpmToTps(double rpm) {
        return rpm * 28.0 / 60.0;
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
//        flowerL.setPosition(position);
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



    //Voltage Sensor
    public double getBatteryVoltage(HardwareMap hardwareMap) {
        double result = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) {
                result = Math.min(result, voltage);
            }
        }
        return result;
    }
}
