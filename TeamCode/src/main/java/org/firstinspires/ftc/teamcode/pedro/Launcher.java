package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Launcher {
    private static final double TICKS_PER_REV = 28.0; // 1:1, 6000 RPM Yellow Jacket

    private final DcMotorEx mainLauncher, mainLauncher2;
    private final CRServo turretServo;
    private final AnalogInput turretEncoder;

    private final double q1 = 0.1; // first control point
    private final double q2 = 0.8; // second control point
    private final double m = 0.2; // height at which it switches
    private final double r = 1.0; // radius

    public Launcher(HardwareMap hardwareMap) {
        mainLauncher = hardwareMap.get(DcMotorEx.class, "mlf");
        mainLauncher2 = hardwareMap.get(DcMotorEx.class, "mlb");
        mainLauncher.setDirection(DcMotorSimple.Direction.REVERSE);
        mainLauncher.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        mainLauncher2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        turretEncoder = hardwareMap.get(AnalogInput.class, "turretEncoder");
        turretServo = hardwareMap.get(CRServo.class, "turretServo");
    }

    public double interp(double t) {
        if (t >= 0) {
            if (t < q1) {
                double p = t / q1;
                return m * p * p;
            } else if (t < q2) {
                double p = q2 - q1;
                return m + (1.0 - m) * (t - q1) / p;
            } else {
                return 1.0;
            }
        } else{
            return -interp(-t);
        }
    }

    public double getRPM() {
        return mainLauncher.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getRPM2() {
        return mainLauncher2.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public void setRPM(double rpm) {
        mainLauncher.setVelocity(rpm * TICKS_PER_REV / 60.0);
    }

    public void setRPM2(double rpm) {
        mainLauncher2.setVelocity(rpm * TICKS_PER_REV / 60.0);
    }

    private enum TurnDirection {
        Left,
        Stay,
        Right,
    }

    private double modDistance(double currentAngle, double targetAngle) {
        return AngleUnit.normalizeDegrees(targetAngle - currentAngle) / 180.0;
    }

    private TurnDirection getTurnDirection(double currentAngle, double targetAngle) {
        double distance = modDistance(currentAngle, targetAngle);
        if (distance < 0) {
            return TurnDirection.Left;
        } else if (distance > 0) {
            return TurnDirection.Right;
        } else {
            return TurnDirection.Stay;
        }
    }

    public void updateAngle(double targetAngle) {
        double currentAngle = getAngle();
        double distance = modDistance(currentAngle, targetAngle);
        switch (getTurnDirection(currentAngle, targetAngle)) {
            case Left:
            case Right:
                turretServo.setPower(interp(distance));
                break;
            default:
                turretServo.setPower(0.0);
                break;
        }
    }

    public double findPowers(double targetAngle) {
        double currentAngle = getAngle();
        double distance = modDistance(currentAngle, targetAngle);
        switch (getTurnDirection(currentAngle, targetAngle)) {
            case Left:
            case Right:
                return interp(distance);
            default:
                return 0;
        }
    }

    public double getAngle() {
        return mapValue(getTurretEncoderVoltage(), 0.0, 3.3, 0.0, 360.0);
    }

    public double getTurretEncoderVoltage() {
        return turretEncoder.getVoltage();
    }

    public void setTurretPower(double power) {
        turretServo.setPower(power);
    }

    public double getTurretPower() {
        return turretServo.getPower();
    }

    public void stop() {
        mainLauncher.setPower(0.0);
        mainLauncher2.setPower(0.0);
        setTurretPower(0.0);
    }

    public double mapValue(double value, double in_min, double in_max, double out_min, double out_max) {
        return (value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
    }
}
