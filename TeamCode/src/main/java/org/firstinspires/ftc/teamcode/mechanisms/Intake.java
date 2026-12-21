package org.firstinspires.ftc.teamcode.mechanisms;

import static com.pedropathing.ivy.commands.Commands.conditional;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.data.math.Calc;
import org.firstinspires.ftc.teamcode.data.Hardware;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

public class Intake implements Mechanism {

    public enum IntakeState {
        FORWARD, REVERSE, OFF, CALIB
    }

    private static final double FORWARD = 1.0;
    private static final double REVERSE = -1.0;
    private static final double OFF = 0.0;
    private static final double CALIB_DELTA = 0.1;

    private static final double RAMP_UP_POS = 0.16;
    private static final double RAMP_DOWN_POS = 0.55;
    private static final double RAMP_DELTA = 0.01;

    private final NextMotor intakeMotor = Hardware.intakeMotor;
    private final NextServo leftRampServo = Hardware.leftIntakeRampServo;
    private final NextServo rightRampServo = Hardware.rightIntakeRampServo;

    private IntakeState intakeState;
    private double powerValue = 0.0;

    public Intake() {
        intakeMotor.setDirection(NextMotor.Direction.REVERSE);
        setState(IntakeState.OFF);
    }

    public Command init(){
        return setRampUp();
    }

    public double getPower() {
        return intakeMotor.getThrottle();
    }

    private void setState(IntakeState state) {
        if (intakeState == state) return;

        intakeState = state;

        switch (state) {
            case FORWARD:
                powerValue = FORWARD;
                break;
            case REVERSE:
                powerValue = REVERSE;
                break;
            case OFF:
                powerValue = OFF;
                break;
            case CALIB:
                break;
        }

        intakeMotor.setThrottle(powerValue);
    }

    public void forward() {
        setState(IntakeState.FORWARD);
    }

    public void reverse() {
        setState(IntakeState.REVERSE);
    }

    public void off() {
        setState(IntakeState.OFF);
    }

    public void cycle() {
        if (intakeState == IntakeState.FORWARD) {
            reverse();
        } else if (intakeState == IntakeState.REVERSE) {
            forward();
        }
    }

    public Command setForward() {
        return instant(this::forward);
    }

    public Command setReverse() {
        return instant(this::reverse);
    }

    public Command setOff() {
        return instant(this::off);
    }

    public double getRampPosition() {
        return leftRampServo.getPosition();
    }

    public void setRampPosition(double pos) {
        double x = Calc.clamp(pos, 0.0, 1.0);

        leftRampServo.setPosition(x);
        rightRampServo.setPosition(1.0 - x);
    }

    public Command setRampUp() {
        return instant(() -> setRampPosition(RAMP_UP_POS));
    }

    public Command setRampDown() {
        return instant(() -> setRampPosition(RAMP_DOWN_POS));
    }

    public Command toggleRamp() {
        return conditional(
                () -> Math.abs(getRampPosition() - RAMP_UP_POS) < 0.001,
                setRampDown(),
                setRampUp()
        );
    }

    private Command adjustPower(double delta) {
        return instant(() -> {
            intakeState = IntakeState.CALIB;
            powerValue = Calc.clamp(powerValue + delta, REVERSE, FORWARD);
            intakeMotor.setThrottle(powerValue);
        });
    }

    public Command increasePower() {
        return adjustPower(CALIB_DELTA);
    }

    public Command decreasePower() {
        return adjustPower(-CALIB_DELTA);
    }

    public Command increment(double i) {
        return instant(() -> setRampPosition(getRampPosition() + i));
    }

    public Command incrementRamp() {
        return increment(RAMP_DELTA);
    }

    public Command decrementRamp() {
        return increment(-RAMP_DELTA);
    }

    public void debug() {
        Telemetry.log("INTAKE STATE", intakeState);
        Telemetry.log("INTAKE MOTOR POWER", getPower());
        Telemetry.log("RAMP POSITION", getRampPosition());
    }
}