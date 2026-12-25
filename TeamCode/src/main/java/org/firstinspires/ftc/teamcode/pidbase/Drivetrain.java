package org.firstinspires.ftc.teamcode.pidbase;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Robot-centric mecanum drive.
 * Left stick moves, right stick turns, hold right bumper for slow.
 */
public class Drivetrain {

    private static final double SLOW_SCALE = 0.35;
    private static final double STRAFE_CORRECTION = 1.1; // Mecanum strafes slower than it drives
    private static final double STICK_DEADZONE = 0.08;   // Ignore stick drift near center

    private final DcMotor frontLeft, frontRight, backLeft, backRight;

    public Drivetrain(HardwareMap hardwareMap) {
        // Names must match your Robot Configuration
        frontLeft = init(hardwareMap, "frontLeft", DcMotorSimple.Direction.REVERSE);
        backLeft = init(hardwareMap, "backLeft", DcMotorSimple.Direction.REVERSE);
        frontRight = init(hardwareMap, "frontRight", DcMotorSimple.Direction.FORWARD);
        backRight = init(hardwareMap, "backRight", DcMotorSimple.Direction.FORWARD);
    }

    private static DcMotor init(HardwareMap map, String name, DcMotorSimple.Direction direction) {
        DcMotor motor = map.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        return motor;
    }

    private static double deadzone(double value) {
        return Math.abs(value) > STICK_DEADZONE ? value : 0;
    }

    public void drive(Gamepad gamepad) {
        double forward = -deadzone(gamepad.left_stick_y); // Stick up reads negative
        double strafe = deadzone(gamepad.left_stick_x) * STRAFE_CORRECTION;
        double turn = deadzone(gamepad.right_stick_x);

        // Scale all four together so no motor exceeds 1.0 and the direction stays correct
        double max = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);
        double scale = (gamepad.right_bumper ? SLOW_SCALE : 1.0) / max;

        frontLeft.setPower((forward + strafe + turn) * scale);
        backLeft.setPower((forward - strafe + turn) * scale);
        frontRight.setPower((forward - strafe - turn) * scale);
        backRight.setPower((forward + strafe - turn) * scale);
    }
}