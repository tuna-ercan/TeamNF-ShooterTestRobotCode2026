// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Shooter;

import com.ctre.phoenix6.hardware.TalonFX;

import frc.robot.Constants.ShooterConstants;

/** Add your docs here. */
public class ShooterHardware implements ShooterStructure {
    private final TalonFX shooterMotor = new TalonFX(ShooterConstants.SHOOTER_MOTOR_CAN_ID);
    private final TalonFX hoodMotor = new TalonFX(ShooterConstants.HOOD_MOTOR_CAN_ID);
    private final TalonFX feederMotor = new TalonFX(ShooterConstants.FEEDER_MOTOR_CAN_ID);

    // simple backing fields for goals, PID values and last outputs
    private double shooterGoal = 0.0;
    private double hoodGoal = 0.0;
    private double shooterPID = 0.0;
    private double hoodPID = 0.0;
    private double lastShooterOutput = 0.0;
    private double lastHoodOutput = 0.0;

    @Override
    public double getShooterRpm() {
        // Placeholder: return last output as a proxy. Replace with actual sensor read.
        return lastShooterOutput;
    }

    @Override
    public double getHoodRpm() {
        // Placeholder: return last output as a proxy. Replace with actual sensor read.
        return lastHoodOutput;
    }

    @Override
    public double getFlyWheelRpm() {
        // Alias for shooter RPM; replace with actual flywheel sensor if different.
        return getShooterRpm();
    }

    @Override
    public double getShooterCurrent() {
        // Placeholder: no current read implemented yet.
        return 0.0;
    }

    @Override
    public double getHoodCurrent() {
        // Placeholder: no current read implemented yet.
        return 0.0;
    }

    @Override
    public void setShooterMotor(double power) {
        lastShooterOutput = power;
        // TODO: actually command shooterMotor using Phoenix6 API in update() or here.
    }

    @Override
    public void setHoodMotor(double power) {
        lastHoodOutput = power;
        // TODO: actually command hoodMotor using Phoenix6 API in update() or here.
    }

    @Override
    public void setSubsystem(double shooterPower, double hoodPower) {
        setShooterMotor(shooterPower);
        setHoodMotor(hoodPower);
    }

    @Override
    public void setShooterMotorPID(double goal) {
        shooterPID = goal;
        shooterGoal = goal;
        // TODO: implement PID control to convert goal -> motor output.
    }

    @Override
    public void setHoodMotorPID(double goal) {
        hoodPID = goal;
        hoodGoal = goal;
        // TODO: implement PID control to convert goal -> motor output.
    }

    @Override
    public void setSubsystemPID(double shooterGoal, double hoodGoal) {
        setShooterMotorPID(shooterGoal);
        setHoodMotorPID(hoodGoal);
    }

    @Override
    public void update() {
        // Apply last outputs to hardware here when ready to integrate real motor commands.
        // Example: use Phoenix6 API to set percent outputs or closed-loop targets.
        // e.g. (pseudocode) shooterMotor.set(ControlMode.PercentOutput, lastShooterOutput);
        // Keep update() empty for now to remain compile-safe.
    }
}
