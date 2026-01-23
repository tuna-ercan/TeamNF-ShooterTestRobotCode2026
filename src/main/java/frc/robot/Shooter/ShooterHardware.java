// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Shooter;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.ShooterConstants;

/** Add your docs here. */
public class ShooterHardware implements ShooterStructure {

    // Motor Values
    private double currentShooterVelocity;
    private double currentHoodVelocity;
    private double shooterMotorCurrent;
    private double hoodMotorCurrent;
    private double flyWheelRpm;

    // Motors
    private final TalonFX shooterMotor;
    private final TalonFX hoodMotor;

    // Control
    private final VelocityVoltage shooterVelocityVoltage;
    private final VelocityVoltage hoodVelocityVoltage;
    private final NeutralOut shooterBrake;
    private final NeutralOut hoodBrake;


    public ShooterHardware() {
        // Initialize motors here
        shooterMotor = new TalonFX(ShooterConstants.SHOOTER_MOTOR_CAN_ID);
        hoodMotor = new TalonFX(ShooterConstants.HOOD_MOTOR_CAN_ID);

        // Motor values
        currentShooterVelocity = 0.0;
        currentHoodVelocity = 0.0;
        shooterMotorCurrent = 0.0;
        hoodMotorCurrent = 0.0;
        flyWheelRpm = 0.0;

        shooterVelocityVoltage = ShooterConstants.shooterVelocityControl;
        hoodVelocityVoltage = ShooterConstants.hoodVelocityControl;
        shooterBrake = ShooterConstants.shooterBrake;
        hoodBrake = ShooterConstants.hoodBrake;


        /* Retry config apply up to 5 times, report if failure */
        StatusCode status = StatusCode.StatusCodeNotInitialized;
        for (int i = 0; i < 5; ++i) {
            status = shooterMotor.getConfigurator().apply(ShooterConstants.shooterConfigs);
            if (status.isOK()) break;
        }
        if (!status.isOK()) {
            System.out.println("Could not apply configs, error code: " + status.toString());
        }
        status = StatusCode.StatusCodeNotInitialized;
        for (int i = 0; i < 5; ++i) {
            status = hoodMotor.getConfigurator().apply(ShooterConstants.hoodConfigs);
            if (status.isOK()) break;
        }
        if (!status.isOK()) {
            System.out.println("Could not apply configs, error code: " + status.toString());
        }
    }

    private void updateVariables() {
        currentShooterVelocity = shooterMotor.getVelocity().getValueAsDouble();
        currentHoodVelocity = hoodMotor.getVelocity().getValueAsDouble();
        shooterMotorCurrent = shooterMotor.getStatorCurrent().getValueAsDouble();
        hoodMotorCurrent = hoodMotor.getStatorCurrent().getValueAsDouble();
        flyWheelRpm = (currentShooterVelocity*60)/ShooterConstants.SHOOTER_GEAR_REDUCTION; 

        SmartDashboard.putNumber("ShooterRPS", shooterMotor.getVelocity().getValueAsDouble());
    }

        public void updateShooterPID()
    {
        shooterMotor.getConfigurator().refresh(
            ShooterConstants.shooterPIDConfigs
                .withKV(SmartDashboard.getNumber("HoodKV", 0))
                .withKS(SmartDashboard.getNumber("HoodKS", 0))
                .withKP(SmartDashboard.getNumber("HoodKP", 0))
        );
    }

    public void updateHoodPID()
    {
        hoodMotor.getConfigurator().refresh(
            ShooterConstants.shooterPIDConfigs
                .withKV(SmartDashboard.getNumber("HoodKV", 0))
                .withKS(SmartDashboard.getNumber("HoodKS", 0))
                .withKP(SmartDashboard.getNumber("HoodKP", 0))
        );
    }

    @Override
    public double getShooterVelocity() {
        // Placeholder: return last output as a proxy. Replace with actual sensor read.
        return currentShooterVelocity;
    }

    @Override
    public double getHoodVelocity() {
        // Placeholder: return last output as a proxy. Replace with actual sensor read.
        return currentHoodVelocity;
    }

    @Override
    public double getFlyWheelRpm() {
        // Alias for shooter RPM; replace with actual flywheel sensor if different.
        return flyWheelRpm;
    }

    @Override
    public double getShooterCurrent() {
        // Placeholder: no current read implemented yet.
        return shooterMotorCurrent;
    }

    @Override
    public double getHoodCurrent() {
        // Placeholder: no current read implemented yet.
        return hoodMotorCurrent;
    }

    @Override
    public void setShooterMotor(double power) {
        shooterMotor.set(power);
    }

    @Override
    public void setHoodMotor(double power) {
        hoodMotor.set(power);
    }

    @Override
    public void setSubsystem(double shooterPower, double hoodPower) {
        setShooterMotor(shooterPower);
        setHoodMotor(hoodPower);
    }

    @Override
    public void setShooterMotorPID(double goal) {
        shooterMotor.setControl(shooterVelocityVoltage.withVelocity(goal));
    }

    @Override
    public void setHoodMotorPID(double goal) {
        hoodMotor.setControl(hoodVelocityVoltage.withVelocity(goal));
    }

    @Override
    public void setSubsystemPID(double shooterGoal, double hoodGoal) {
        setShooterMotorPID(shooterGoal);
        setHoodMotorPID(hoodGoal);
    }

    @Override
    public void setFlyWheelRPM(double rpm) {
        double rps = (rpm / 60.0) * ShooterConstants.SHOOTER_GEAR_REDUCTION;
        setShooterMotorPID(rps);
        setHoodMotorPID(rps * ShooterConstants.SHOOTER_TO_HOOD_RATIO);
    }

    @Override   
    public void update() {
        updateVariables();
    }
}
