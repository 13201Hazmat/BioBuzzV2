package org.firstinspires.ftc.teamcode.mechanisms;

import static dev.nextftc.units.Units.RotationsPerMinute;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.data.Hardware;
import org.firstinspires.ftc.teamcode.data.math.Calc;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

public class Launcher implements Mechanism {

    public enum LauncherState {
        OFF, IDLE, SPINUP, READY, POWER
    }

    private static final double READY_TOLERANCE = 25.0;
    private static final double EXIT_TOLERANCE = 75.0;

    private static final double IDLE_SPEED = 4200.0;

    private static final double OPEN_POS = 0.37;
    private static final double CLOSE_POS = 0.02;

    private static final double BANG_THRESHOLD = 1000.0;
    private static final double BANG_POWER = 1.0;
    private static final double BANG_HYSTERESIS = 10.0;

    private static final double RPM_DELTA = 25.0;
    private static final double POWER_DELTA = 0.1;
    private static final double KS_DELTA = 0.001;
    private static final double KP_DELTA = 0.0001;

    private final NextMotor rightLauncher = Hardware.rightLauncherMotor;
    private final NextMotor leftLauncher = Hardware.leftLauncherMotor;
    private final NextServo launcherGate = Hardware.launcherGateServo;

    private double kV = 0.00017;
    private double kS = 0.113;
    private double kP = 0.0057;

    private double targetVelocity = 0.0;
    private double currentRPM = 0.0;
    private double offset = 0.0;
    private double manualPower = 0.0;
    private double lastVelocitySetpoint = Double.NaN;

    private boolean bangBangEnabled = true;
    private boolean bangActive = false;

    private LauncherState launcherState;

    public Launcher() {
        leftLauncher.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
        rightLauncher.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);

        leftLauncher.follow(rightLauncher, NextMotor.Direction.REVERSE);

        rightLauncher.getVelocityConstants().setKV(kV);
        rightLauncher.getVelocityConstants().setKS(kS);
        rightLauncher.getVelocityConstants().setKP(kP);

        off();
    }

    public Command init() {
        return closeGate();
    }

    public LauncherState getLauncherState() {
        return launcherState;
    }

    public double getPower() {
        return rightLauncher.getThrottle();
    }

    public double getCurrentRPM() {
        return currentRPM;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getEffectiveTargetVelocity() {
        return targetVelocity > 0.0
                ? Math.max(0.0, targetVelocity + offset)
                : 0.0;
    }

    public double getError() {
        return Math.abs(getEffectiveTargetVelocity() - currentRPM);
    }

    public double getOffset() {
        return offset;
    }

    public boolean isReady() {
        return launcherState == LauncherState.READY;
    }

    public boolean isAtVelocity() {
        return (launcherState == LauncherState.SPINUP || isReady())
                && getEffectiveTargetVelocity() > 0.0
                && getError() <= READY_TOLERANCE;
    }

    public void off() {
        if (launcherState == LauncherState.OFF) return;

        launcherState = LauncherState.OFF;
        targetVelocity = 0.0;
        manualPower = 0.0;
        bangActive = false;
        lastVelocitySetpoint = Double.NaN;

        rightLauncher.setThrottle(0.0);
    }

    public void setIdle() {
        launcherState = LauncherState.IDLE;
        targetVelocity = IDLE_SPEED;
    }

    public void setTargetVelocity(double rpm) {
        if (!Double.isFinite(rpm) || rpm <= 0.0) {
            off();
            return;
        }

        boolean targetChanged = targetVelocity != rpm;

        targetVelocity = rpm;

        if (!isReady() || (targetChanged && getError() > READY_TOLERANCE)) {
            launcherState = LauncherState.SPINUP;
        }
    }

    public void autoSetVelocity(Pose current) {
        setTargetVelocity(Calc.getVelocity(current));
    }

    public void incrementRPM() {
        setTargetVelocity(targetVelocity + RPM_DELTA);
    }

    public void decrementRPM() {
        setTargetVelocity(targetVelocity - RPM_DELTA);
    }

    public void adjustOffset(boolean increase) {
        offset += increase ? RPM_DELTA : -RPM_DELTA;

        if (isReady() && getError() > READY_TOLERANCE) {
            launcherState = LauncherState.SPINUP;
        }
    }

    public void setBangBangEnabled(boolean enabled) {
        bangBangEnabled = enabled;
    }

    public boolean isBangBangEnabled() {
        return bangBangEnabled;
    }

    private void applyControl() {
        double goal = getEffectiveTargetVelocity();

        if (goal <= 0.0) {
            if (bangActive || lastVelocitySetpoint != 0.0) {
                rightLauncher.setThrottle(0.0);
                lastVelocitySetpoint = 0.0;
            }

            bangActive = false;
            return;
        }

        double threshold = bangActive
                ? BANG_THRESHOLD - BANG_HYSTERESIS
                : BANG_THRESHOLD;

        if (bangBangEnabled && goal - currentRPM > threshold) {
            if (!bangActive) {
                rightLauncher.setThrottle(BANG_POWER);
                bangActive = true;
                lastVelocitySetpoint = Double.NaN;
            }

            return;
        }

        bangActive = false;

        if (lastVelocitySetpoint != goal) {
            rightLauncher.setVelocitySetpoint(RotationsPerMinute.of(goal));
            lastVelocitySetpoint = goal;
        }
    }

    private void updateState() {
        if (launcherState != LauncherState.SPINUP && !isReady()) return;

        double error = getError();

        if (getEffectiveTargetVelocity() <= 0.0) {
            launcherState = LauncherState.SPINUP;
        } else if (isReady()) {
            if (error > EXIT_TOLERANCE) {
                launcherState = LauncherState.SPINUP;
            }
        } else if (error <= READY_TOLERANCE) {
            launcherState = LauncherState.READY;
        }
    }

    public void setPower(double power) {
        power = Calc.clamp(power, -1.0, 1.0);

        if (launcherState == LauncherState.POWER && manualPower == power) {
            return;
        }

        launcherState = LauncherState.POWER;
        manualPower = power;
        bangActive = false;
        lastVelocitySetpoint = Double.NaN;

        rightLauncher.setThrottle(manualPower);
    }

    public void increasePower() {
        double power = launcherState == LauncherState.POWER
                ? manualPower
                : getPower();

        setPower(power + POWER_DELTA);
    }

    public void decreasePower() {
        double power = launcherState == LauncherState.POWER
                ? manualPower
                : getPower();

        setPower(power - POWER_DELTA);
    }

    public double getLauncherGatePos() {
        return launcherGate.getPosition();
    }

    private void setGate(double position) {
        launcherGate.setPosition(Calc.clamp(position, 0.0, 1.0));
    }

    private Command setGatePosition(double position) {
        return instant(() -> setGate(position));
    }

    public Command openGate() {
        return setGatePosition(OPEN_POS);
    }

    public Command closeGate() {
        return setGatePosition(CLOSE_POS);
    }

    public Command increment(double delta) {
        return instant(() -> setGate(getLauncherGatePos() + delta));
    }

    public Command setZero() {
        return setGatePosition(0.0);
    }

    public void setKV(double kV) {
        this.kV = kV;
        rightLauncher.getVelocityConstants().setKV(kV);
    }

    public void setKS(double kS) {
        this.kS = kS;
        rightLauncher.getVelocityConstants().setKS(kS);
    }

    public void setKP(double kP) {
        this.kP = kP;
        rightLauncher.getVelocityConstants().setKP(kP);
    }

    public void increaseKS() {
        setKS(kS + KS_DELTA);
    }

    public void decreaseKS() {
        setKS(Math.max(0.0, kS - KS_DELTA));
    }

    public void increaseKP() {
        setKP(kP + KP_DELTA);
    }

    public void decreaseKP() {
        setKP(Math.max(0.0, kP - KP_DELTA));
    }

    public void PID() {
        Telemetry.log("kV", kV);
        Telemetry.log("kS", kS);
        Telemetry.log("kP", kP);
    }

    public void debug() {
        Telemetry.log("LAUNCHER STATE", launcherState);
        Telemetry.log("LAUNCHER RPM", currentRPM);
        Telemetry.log("TARGET RPM", getEffectiveTargetVelocity());
        Telemetry.log("RPM ERROR", getError());
        Telemetry.log("RPM OFFSET", offset);
        Telemetry.log("BANG BANG ACTIVE", bangActive);
        Telemetry.log("RIGHT POWER", rightLauncher.getThrottle());
        Telemetry.log("LEFT POWER", leftLauncher.getThrottle());
        Telemetry.log("GATE POSITION", getLauncherGatePos());
    }

    @Override
    public void periodic() {
        currentRPM = rightLauncher.getEncoderVelocity().into(RotationsPerMinute);

        if (launcherState == LauncherState.OFF ||
                launcherState == LauncherState.POWER) {
            return;
        }

        updateState();
        applyControl();
    }
}