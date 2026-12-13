package org.firstinspires.ftc.teamcode.Mechanism;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Hybrid Voltage-Compensated Flywheel Fusion Controller for Alpha Cosmos.
 * Combines:
 * 1. EMA-filtered velocity + derivative-on-measurement (kD) + zoned kI anti-windup
 * 2. PVS/PIDF steady-state control (kS + kV * target + kP * error + kI * int - kD * dv/dt) scaled to 12.0V
 * 3. Asymmetric Bang-Bang recovery with hysteresis
 */
public class AlphaFlywheelFusionController {

    public static final double NOMINAL_VOLTAGE = 12.0;

    // Tunable constants (tuned for Alpha Cosmos)
    public static double kS = 0.25000;
    public static double kV = 0.0003150;
    public static double kP = 0.002000;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kIZone = 40.0;
    public static double maxIntegralOutput = 0.15;

    // Asymmetric Bang-Bang + Hysteresis
    public static double bangBangThreshold = 70.0;
    public static double bangBangOvershootThreshold = 20.0;
    public static double bangBangHysteresis = 10.0;

    // EMA Low-Pass Filter on measured velocity (1.0 = raw unfiltered, 0.35 = smooth)
    public static double velocityFilterAlpha = 0.65;

    public static boolean bangBangEnabled = true;
    public static boolean voltageCompensationEnabled = true;

    private enum BangBangState {
        NONE,
        FULL_POWER,
        COAST
    }

    private BangBangState bangBangState = BangBangState.NONE;
    private boolean hasFilteredVelocity = false;
    private double filteredVelocity = 0.0;
    private double prevFilteredVelocity = 0.0;
    private double integralError = 0.0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private boolean hasPrevTime = false;

    public AlphaFlywheelFusionController() {
    }

    public double update(double targetVelocity, double currentVelocity) {
        return update(targetVelocity, currentVelocity, NOMINAL_VOLTAGE);
    }

    public void reset() {
        bangBangState = BangBangState.NONE;
        hasFilteredVelocity = false;
        filteredVelocity = 0.0;
        prevFilteredVelocity = 0.0;
        integralError = 0.0;
        hasPrevTime = false;
    }

    public double getFilteredVelocity() {
        return filteredVelocity;
    }

    private double updateVelocityFilterAndDt(double currentVelocity) {
        double dt = 0.02;
        if (!hasPrevTime) {
            loopTimer.reset();
            hasPrevTime = true;
        } else {
            dt = Math.max(0.001, Math.min(0.1, loopTimer.seconds()));
            loopTimer.reset();
        }

        double alpha = Math.max(0.05, Math.min(1.0, velocityFilterAlpha));
        if (!hasFilteredVelocity) {
            filteredVelocity = currentVelocity;
            prevFilteredVelocity = currentVelocity;
            hasFilteredVelocity = true;
        } else {
            prevFilteredVelocity = filteredVelocity;
            filteredVelocity = alpha * currentVelocity + (1.0 - alpha) * filteredVelocity;
        }
        return dt;
    }

    public double update(double targetVelocity, double currentVelocity, double batteryVoltage) {
        if (targetVelocity <= 0.0) {
            reset();
            return 0.0;
        }

        double dt = updateVelocityFilterAndDt(currentVelocity);
        double error = targetVelocity - filteredVelocity;

        if (bangBangEnabled) {
            double hyst = Math.max(0.0, bangBangHysteresis);
            if (bangBangState == BangBangState.FULL_POWER) {
                if (error <= bangBangThreshold - hyst) {
                    bangBangState = BangBangState.NONE;
                }
            } else if (bangBangState == BangBangState.COAST) {
                if (error >= -bangBangOvershootThreshold + hyst) {
                    bangBangState = BangBangState.NONE;
                }
            }

            if (bangBangState == BangBangState.NONE) {
                if (error > bangBangThreshold) {
                    bangBangState = BangBangState.FULL_POWER;
                } else if (error < -bangBangOvershootThreshold) {
                    bangBangState = BangBangState.COAST;
                }
            }

            if (bangBangState == BangBangState.FULL_POWER) {
                integralError = 0.0;
                return 1.0;
            } else if (bangBangState == BangBangState.COAST) {
                integralError = 0.0;
                return 0.0;
            }
        } else {
            bangBangState = BangBangState.NONE;
        }

        return calculatePIDFInternal(targetVelocity, error, dt, batteryVoltage);
    }

    /** Stage 1 Helper: Static Friction (kS) only — no kV, no kP, no Bang-Bang. */
    public double calculateKsOnly(double batteryVoltage) {
        return clampPower(applyVoltageCompensation(kS, batteryVoltage));
    }

    /** Stage 2 Helper: Feedforward (kS + kV * target) only — no kP, no Bang-Bang. */
    public double calculateFeedforwardOnly(double targetVelocity, double batteryVoltage) {
        if (targetVelocity <= 0.0) {
            return 0.0;
        }
        double rawPower = kS + (kV * targetVelocity);
        return clampPower(applyVoltageCompensation(rawPower, batteryVoltage));
    }

    /** Stage 3 Helper: Full PVS/PIDF (kS + kV * target + kP * error + zoned kI - kD * dv/dt) — no Bang-Bang. */
    public double calculatePVS(double targetVelocity, double currentVelocity, double batteryVoltage) {
        if (targetVelocity <= 0.0) {
            reset();
            return 0.0;
        }
        double dt = updateVelocityFilterAndDt(currentVelocity);
        double error = targetVelocity - filteredVelocity;
        return calculatePIDFInternal(targetVelocity, error, dt, batteryVoltage);
    }

    private double calculatePIDFInternal(double targetVelocity, double error, double dt, double batteryVoltage) {
        if (kI > 0.0 && Math.abs(error) <= kIZone) {
            integralError += error * dt;
            double maxInt = maxIntegralOutput / kI;
            integralError = Math.max(-maxInt, Math.min(maxInt, integralError));
        } else {
            integralError = 0.0;
        }

        double dvDt = (dt > 1e-4) ? ((filteredVelocity - prevFilteredVelocity) / dt) : 0.0;
        double rawPower = kS + (kV * targetVelocity) + (kP * error) + (kI * integralError) - (kD * dvDt);
        return clampPower(applyVoltageCompensation(rawPower, batteryVoltage));
    }

    private double applyVoltageCompensation(double rawPower, double batteryVoltage) {
        if (voltageCompensationEnabled && batteryVoltage > 6.0) {
            return rawPower * (NOMINAL_VOLTAGE / batteryVoltage);
        }
        return rawPower;
    }

    private double clampPower(double power) {
        return Math.max(0.0, Math.min(1.0, power));
    }
}
