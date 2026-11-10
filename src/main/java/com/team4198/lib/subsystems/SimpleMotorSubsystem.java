package com.team4198.lib.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SimpleMotorSubsystem extends SubsystemBase {

    protected final SimpleMotorSubsystemConstants constants;

    protected final Motor leader;

    public SimpleMotorSubsystem(SimpleMotorSubsystemConstants constants) {

        this.constants = constants;

        this.leader = constants.getLeader();
    }

    /**
     * @param pct - percent of the motor speed [-1, 1]
     * 
     * @return A command that runs the motor(s) at a speed until interrupted, then stops.
     */
    public Command setPct(double pct) {

        checkLeader();

        return runEnd(
            () -> leader.setPct(pct),
            () -> leader.stop()
        );
    }

    public Command setRPM(double rpm) {

        checkLeader();

        return runEnd(
            () -> leader.setVelocity(rpm),
            () -> leader.stop()
        );
    }

    public Command setPosition(double rotations) {
        
        checkLeader();

        return runEnd(
            () -> leader.setPosition(rotations), 
            () -> leader.stop()
        );
    }

    /**
     * @return The command that stops the motor(s)
     */
    public Command stop() {
        return setPct(0);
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
     * Checks to see if the leader is null. Used before controlling a motor.
     */
    private void checkLeader() {
        if (leader == null) {
            throw new IllegalArgumentException(
                "Leader motor is not set for" + this.getClass().getSimpleName()
            );
        }
    }




}
