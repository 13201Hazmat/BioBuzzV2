package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;

import org.firstinspires.ftc.teamcode.data.Hardware;

import java.util.function.BooleanSupplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.sensors.NextDigitalSensor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

public class Transfer implements Mechanism {

    public enum TransferMotorState {
        FORWARD, REVERSE, OFF
    }

    private TransferMotorState transferMotorState;

    private static final double FORWARD_SPEED = 1.0;
    private static final double REVERSE_SPEED = -1.0;
    private static final double OFF_SPEED = 0.0;

    private final BooleanSupplier isShooting;
    private boolean lastShooting = false;
    private int lastBallCount = -1;

    private final NextMotor transferMotor = Hardware.transferMotor;
    private final NextDigitalSensor beamBreak1 = Hardware.beamBreak1;
    private final NextDigitalSensor beamBreak2 = Hardware.beamBreak2;
    private final NextDigitalSensor beamBreak3 = Hardware.beamBreak3;
    private final NextDigitalSensor beamBreak4 = Hardware.beamBreak4;

    private final RevBlinkinLedDriver led = Hardware.led;

    private int ballCount = 0;

    public Transfer(BooleanSupplier isShooting) {
        this.isShooting = isShooting;

        transferMotor.setDirection(NextMotor.Direction.FORWARD);
        setState(TransferMotorState.OFF);
    }

    public double getPower() {
        return transferMotor.getThrottle();
    }

    private void setState(TransferMotorState state) {
        if (transferMotorState == state) return;

        transferMotorState = state;

        switch (state) {
            case FORWARD:
                transferMotor.setThrottle(FORWARD_SPEED);
                break;
            case REVERSE:
                transferMotor.setThrottle(REVERSE_SPEED);
                break;
            case OFF:
                transferMotor.setThrottle(OFF_SPEED);
                break;
        }
    }

    public void forward() {
        setState(TransferMotorState.FORWARD);
    }

    public void reverse() {
        setState(TransferMotorState.REVERSE);
    }

    public void off() {
        setState(TransferMotorState.OFF);
    }

    public void cycle() {
        switch (transferMotorState) {
            case FORWARD:
                reverse();
                break;
            case REVERSE:
                off();
                break;
            case OFF:
                forward();
                break;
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

    public int getBallCount() {
        return ballCount;
    }

    public boolean isFull() {
        return ballCount == 4;
    }

    public boolean isEmpty() {
        return ballCount == 0;
    }

    private void updateBallCount() {
        ballCount = (beamBreak1.isTriggered() ? 1 : 0)
                + (beamBreak2.isTriggered() ? 1 : 0)
                + (beamBreak3.isTriggered() ? 1 : 0)
                + (beamBreak4.isTriggered() ? 1 : 0);
    }

    private void updateLED(boolean shooting){
        if (shooting){
            led.setPattern(RevBlinkinLedDriver.BlinkinPattern.LIGHT_CHASE_BLUE);
            return;
        }
        switch (ballCount){
            case 0:
                led.setPattern(RevBlinkinLedDriver.BlinkinPattern.LARSON_SCANNER_RED);
                break;
            case 1:
                led.setPattern(RevBlinkinLedDriver.BlinkinPattern.RED_ORANGE);
                break;
            case 2:
                led.setPattern(RevBlinkinLedDriver.BlinkinPattern.ORANGE);
                break;
            case 3:
                led.setPattern(RevBlinkinLedDriver.BlinkinPattern.YELLOW);
                break;
            case 4:
                led.setPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
        }
    }

    public void debug() {
        Telemetry.log("NUMBER OF BALLS", ballCount);
        Telemetry.log("TRANSFER STATE", transferMotorState);
        Telemetry.log("TRANSFER POWER", getPower());
    }
    @Override
    public void periodic() {
        updateBallCount();

        boolean shooting = isShooting.getAsBoolean();

        if (shooting != lastShooting ||
                (!shooting && ballCount != lastBallCount)) {
            updateLED(shooting);
        }

        lastBallCount = ballCount;
        lastShooting = shooting;
    }
}