package com.team4198.lib.subsystems;

import java.util.Objects;
import java.util.function.DoubleSupplier;

import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public abstract class SimpleMotorSubsystem extends SubsystemBase {

    protected final SimpleMotorSubsystemConstants constants;

    protected final Motor leader;

    public SimpleMotorSubsystem(SimpleMotorSubsystemConstants constants) {

        this.constants = Objects.requireNonNull(constants, "constants");

        this.leader = Objects.requireNonNull(
            constants.getLeader(), 
            getClass().getSimpleName() + " has no leader motor"
        );

        for (var f : constants.getFollowers()) {
            leader.addFollower(f.motor(), f.inverted());
        }

        setName(constants.getName());
    }

    /**
     * Please note that if you override the periodic method, position, velocity, and current telemetry will be stopped.
     */
    @Override
    public void periodic() {

        SmartDashboard.putNumber(constants.getName() + "/position", getPosition());

        SmartDashboard.putNumber(constants.getName() + "/velocity", getVelocity());
        
        SmartDashboard.putNumber(constants.getName() + "/current", getCurrent());
    }

    /**
     * @param pct - percent of the motor speed [-1, 1]
     * 
     * @return A command that runs the motor(s) at a speed until interrupted, then stops.
     */
    public Command setPct(double pct) {
        return runEnd(
            () -> leader.setPct(pct),
            leader::stop
        );
    }

    public Command setPct(DoubleSupplier pct) {
        return runEnd(
            () -> leader.setPct(pct.getAsDouble()), 
            leader::stop
        );
    }

    public Command setRPM(double rpm) {
        return runEnd(
            () -> leader.setRPM(rpm),
            leader::stop
        );
    }

    public Command setPosition(double rotations) {
        return runOnce(
            () -> leader.setPosition(rotations)
        );
    }

    /**
     * @return The command that stops the motor(s)
     */
    public Command stop() {
        return runOnce(leader::stop);
    }

    public Command zero() {
        return runOnce(() -> leader.resetPosition(0)).ignoringDisable(true);
    }

    /**
     * @return The encoder position in rotations
     */
    public double getPosition() {
        return leader.getPosition();
    }

    /**
     * @return The encoder velocity in rotations per minute
     */
    public double getVelocity() {
        return leader.getVelocity();
    }

    /**
     * @return The setpoint of the motor's pid
     */
    public double getSetpoint() {
        return leader.getSetpoint();
    }

    /**
     * @return The error of the pid loop (setpoint - measurement)
     */
    public double getError() {
        return leader.getError();
    }

    /**
     * @return The motor's output current in Amps
     */
    public double getCurrent() {
        return leader.getCurrent();
    }

    /**
     * @return The type of the motor (kBrushed or kBrushless)
     */
    public MotorType getType() {
        return leader.getType();
    }

    /**
     * @param tolerance - tolerance on either side of the setpoint
     * 
     * @return True when the measurement is at the setpoint within +/- the tolerance
     */
    public boolean atSetpoint(double tolerance) {
        return Math.abs(getError()) <= tolerance;
    }
}
