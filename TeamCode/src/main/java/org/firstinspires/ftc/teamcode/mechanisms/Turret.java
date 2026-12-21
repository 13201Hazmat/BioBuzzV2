package org.firstinspires.ftc.teamcode.mechanisms;

import static dev.nextftc.units.Units.Degrees;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.data.Hardware;
import org.firstinspires.ftc.teamcode.data.math.Calc;

import dev.nextftc.control.feedback.PIDCoefficients;
import dev.nextftc.control.feedback.PIDController;
import dev.nextftc.hardware.actuators.NextCRServo;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

public class Turret implements Mechanism {

    private static final int TICKS_PER_REV = 8192;
    private static final double GEAR_RATIO = 1.0;
    private static final double DEGREES_PER_TICK =
            360.0 / (TICKS_PER_REV * GEAR_RATIO);

    private static final double TOLERANCE = 0.75;

    private final NextCRServo turretServo1 = Hardware.turretServo1;
    private final NextCRServo turretServo2 = Hardware.turretServo2;
    private final NextCRServo turretServo3 = Hardware.turretServo3;

    private final NextMotor encoder = Hardware.frontLeft;

    private final PIDCoefficients pidCoefficients =
            new PIDCoefficients(0.0, 0.0, 0.0);

    private final PIDController pid =
            new PIDController(pidCoefficients);

    private double encoderOffset = 0.0;
    private double currentTicks = 0.0;
    private double currentAngle = 0.0;
    private double currentVelocity = 0.0;
    private double targetAngle = 0.0;

    private long previousTime = 0;

    private boolean tracking = false;

    public Turret() {
        turretServo1.setDirection(NextMotor.Direction.FORWARD);
        turretServo2.setDirection(NextMotor.Direction.FORWARD);
        turretServo3.setDirection(NextMotor.Direction.FORWARD);

        pid.enableContinuousInput(0.0, 360.0);

        zeroEncoder();
    }

    private double getRawTicks() {
        return encoder.getEncoderPosition().into(Degrees)
                / encoder.getAnglePerCount().into(Degrees);
    }

    public void zeroEncoder() {
        stop();

        encoderOffset = getRawTicks();

        currentTicks = 0.0;
        currentAngle = 0.0;
        currentVelocity = 0.0;
        targetAngle = 0.0;
        previousTime = 0;

        pid.reset();
    }

    public double getTicks() {
        return currentTicks;
    }

    public double getAngle() {
        return normalizeAngle(currentAngle);
    }

    public double getVelocity() {
        return currentVelocity;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public double getError() {
        return Math.IEEEremainder(targetAngle - currentAngle, 360.0);
    }

    public boolean isAligned() {
        return tracking && Math.abs(getError()) <= TOLERANCE;
    }

    private double normalizeAngle(double angle) {
        return (angle % 360.0 + 360.0) % 360.0;
    }

    public void setTurretAngle(double angle) {
        targetAngle = normalizeAngle(angle);

        if (!tracking) {
            pid.reset();
            tracking = true;
        }
    }

    public void trackGoal(Pose goal, Pose robot) {
        setTurretAngle(Calc.turretKinematics(goal, robot));
    }

    private void applyPower(double power) {
        power = Calc.clamp(power, -1.0, 1.0);

        turretServo1.setPower(power);
        turretServo2.setPower(power);
        turretServo3.setPower(power);
    }

    public void setManualPower(double power) {
        tracking = false;
        applyPower(power);
    }

    public void stop() {
        setManualPower(0.0);
    }

    private void updateEncoder() {
        long now = System.nanoTime();

        currentTicks = getRawTicks() - encoderOffset;

        double angle = currentTicks * DEGREES_PER_TICK;
        double dt = (now - previousTime) * 1e-9;

        if (previousTime != 0 && dt > 0.0) {
            currentVelocity = (angle - currentAngle) / dt;
        }

        currentAngle = angle;
        previousTime = now;
    }

    private void applyControl() {
        double power = pid.calculateFromReference(
                targetAngle,
                getAngle(),
                0.0,
                currentVelocity
        );

        applyPower(power);
    }

    public void debug() {
        Telemetry.log("TURRET ANGLE", getAngle());
        Telemetry.log("TARGET ANGLE", targetAngle);
        Telemetry.log("TURRET ERROR", getError());
        Telemetry.log("TURRET VELOCITY", currentVelocity);
        Telemetry.log("TURRET POWER", turretServo1.getPower());
        Telemetry.log("ENCODER TICKS", currentTicks);
    }

    @Override
    public void periodic() {
        updateEncoder();

        if (tracking) {
            applyControl();
        }
    }
}