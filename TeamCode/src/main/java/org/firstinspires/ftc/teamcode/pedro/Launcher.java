package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class Launcher {
    private final DcMotorEx mainLauncher, mainLauncher2;
    private final CRServo turretServo;
    private final AnalogInput turretEncoder;
    private static final int COUNTS_PER_REV = 1;

    private final double q1 = 0.1; // first control point
    private final double q2 = 0.3; // second control point
    private final double m = 0.2; // height at which it switches
    private final double r = 1.0; // radius

    public Launcher() {
        mainLauncher = hardwareMap.get(DcMotorEx.class, "ml");
        mainLauncher2 = hardwareMap.get(DcMotorEx.class, "ml2");
        mainLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        mainLauncher2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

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
                return (t - q1) / p;
            } else {
                return 1.0;
            }
        } else{
            return -interp(-t);
        }
    }

    public double getRPM() {
        return mainLauncher.getVelocity() * 60 / COUNTS_PER_REV;
    }

    public double getRPM2() {
        return mainLauncher2.getVelocity() * 60 / COUNTS_PER_REV;
    }

    public void setRPM(double rpm) {
        mainLauncher.setVelocity(rpm * COUNTS_PER_REV / 60);
    }

    public void setRPM2(double rpm) {
        mainLauncher2.setVelocity(rpm * COUNTS_PER_REV / 60);
    }

    private enum TurnDirection {
        Left,
        Stay,
        Right,
    }

    private double modDistance(double x, double y) {
        return (x - y) % 360 - 180;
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
                mainLauncher.setPower(interp(distance));
                break;
            default:
                break;
        }
    }

    public double getAngle() {
        return mapValue(turretEncoder.getVoltage(), 0.0, 3.3, 0.0, 360.0);
    }

    public double mapValue(double value, double in_min, double in_max, double out_min, double out_max) {
        return (value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
    }
}