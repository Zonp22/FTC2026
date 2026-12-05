package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Iterator;

@TeleOp(name = "Nectar Flywheel Tuner", group = "Tuning")
public class NectarFlywheelTuner extends LinearOpMode {
    private static final double POLLEN_GATE_OPEN = 0;
    private static final double POLLEN_GATE_CLOSED = 1.0;

    public static double kS = 0.05, kV = 0.00036, kP = 0.003;
    public static double targetVelocity = 1380; // ticks/sec
    public static double manualPower = 0;      // open-loop test (when target = 0)

    @Override
    public void runOpMode() {
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "nectarshooter");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor transfer = hardwareMap.get(DcMotor.class, "transfer");
        Servo pollenGate = hardwareMap.get(Servo.class, "nectargate");

        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setDirection(DcMotor.Direction.REVERSE);
        transfer.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        VoltageSensor voltageSensor = sensors.hasNext() ? sensors.next() : null;

        telemetry.addLine("Flywheel ready");
        telemetry.addLine("Right stick: left/right selects, up/down adjusts");
        telemetry.addLine("G1 LB: intake/transfer | G1 B: gate | G2 A: shoot");
        if (voltageSensor == null) {
            telemetry.addLine("No voltage sensor. Using 12 V for compensation.");
        }
        telemetry.update();

        String[] tuningFields = {"targetVelocity", "manualPower", "kS", "kV", "kP"};
        int selectedField = 0;
        boolean stickWasHorizontal = false;
        boolean stickWasVertical = false;
        boolean gateOpen = true;
        boolean shooting = false;
        ElapsedTime adjustTimer = new ElapsedTime();
        ElapsedTime shootingTimer = new ElapsedTime();

        waitForStart();
        if (isStopRequested()) {
            return;
        }
        pollenGate.setPosition(POLLEN_GATE_OPEN);
        boolean aWasPressed = gamepad2.a;
        boolean bWasPressed = gamepad1.b;

        try {
            while (opModeIsActive()) {
                float stickX = gamepad1.right_stick_x;
                float stickY = gamepad1.right_stick_y;
                boolean horizontal = Math.abs(stickX) > 0.6 && Math.abs(stickX) > Math.abs(stickY);
                boolean vertical = Math.abs(stickY) > 0.6 && !horizontal;
                if (horizontal && !stickWasHorizontal) {
                    int direction = stickX > 0 ? 1 : -1;
                    selectedField = (selectedField + direction + tuningFields.length) % tuningFields.length;
                }
                if (vertical && (!stickWasVertical || adjustTimer.milliseconds() >= 250)) {
                    int direction = stickY < 0 ? 1 : -1;
                    switch (selectedField) {
                        case 0:
                            targetVelocity = Math.max(0, targetVelocity + direction * 20);
                            break;
                        case 1:
                            manualPower = Range.clip(manualPower + direction * 0.01, 0, 1);
                            break;
                        case 2:
                            kS += direction * 0.005;
                            break;
                        case 3:
                            kV = Math.max(0, kV + direction * 0.00001);
                            break;
                        case 4:
                            kP = Math.max(0, kP + direction * 0.00010);
                            break;
                    }
                    adjustTimer.reset();
                }
                stickWasHorizontal = horizontal;
                stickWasVertical = vertical;

                double velocity = shooter.getVelocity();
                double batteryVoltage = voltageSensor != null ? voltageSensor.getVoltage() : 12.0;
                if (!Double.isFinite(batteryVoltage) || batteryVoltage <= 0) {
                    batteryVoltage = 12.0;
                }

                double power = targetVelocity == 0
                        ? manualPower
                        : kS * Math.signum(targetVelocity)
                                + kV * targetVelocity
                                + kP * (targetVelocity - velocity);
                if (targetVelocity != 0) {
                    power *= 12.0 / batteryVoltage;
                }
                double appliedPower = Range.clip(power, -1, 1);
                shooter.setPower(appliedPower);

                boolean aPressed = gamepad2.a;
                boolean bPressed = gamepad1.b;
                if (bPressed && !bWasPressed) {
                    shooting = false;
                    gateOpen = !gateOpen;
                    pollenGate.setPosition(gateOpen ? POLLEN_GATE_OPEN : POLLEN_GATE_CLOSED);
                } else if (aPressed && !aWasPressed && !shooting) {
                    shooting = true;
                    shootingTimer.reset();
                    gateOpen = true;
                    pollenGate.setPosition(POLLEN_GATE_OPEN);
                }
                aWasPressed = aPressed;
                bWasPressed = bPressed;

                double feedPower = gamepad1.left_bumper ? 0.9 : 0.0;
                double intakePower = feedPower;
                if (shooting) {
                    double shootingTime = shootingTimer.seconds();
                    if (shootingTime >= 1.3) {
                        shooting = false;
                        gateOpen = false;
                        pollenGate.setPosition(POLLEN_GATE_CLOSED);
                    } else if (shootingTime >= 0.2) {
                        intakePower = 0.8;
                    }
                }
                intake.setPower(intakePower);
                transfer.setPower(feedPower);

                telemetry.addData("Selected", tuningFields[selectedField]);
                telemetry.addData("target", targetVelocity);
                telemetry.addData("velocity", velocity);
                telemetry.addData("error", targetVelocity - velocity);
                telemetry.addData("shooterPower", appliedPower);
                telemetry.addData("batteryVoltage", batteryVoltage);
                telemetry.addData("pollenGate", gateOpen ? "OPEN" : "CLOSED");
                telemetry.addData("shooting", shooting);
                telemetry.addData("manualPower", "%.3f", manualPower);
                telemetry.addData("kS", "%.5f", kS);
                telemetry.addData("kV", "%.5f", kV);
                telemetry.addData("kP", "%.5f", kP);
                telemetry.update();
            }
        } finally {
            shooter.setPower(0);
            intake.setPower(0);
            transfer.setPower(0);
            pollenGate.setPosition(POLLEN_GATE_CLOSED);
        }
    }
}
