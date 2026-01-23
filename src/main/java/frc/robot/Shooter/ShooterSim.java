package frc.robot.Shooter;

import org.opencv.features2d.FastFeatureDetector;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.motorcontrol.PWMTalonFX;
import edu.wpi.first.wpilibj.simulation.EncoderSim;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.PWMSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Robot;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.ShooterSimConstants;

public class ShooterSim implements ShooterStructure
{
    // Motors
    private final TalonFX shooterMotor;
    private final TalonFX hoodMotor;

    // Motor Values
    private double currentShooterVelocity;
    private double currentHoodVelocity;
    private double shooterMotorCurrent;
    private double hoodMotorCurrent;
    private double flyWheelRpm;

  
    // Control
    private final VelocityVoltage shooterVelocityVoltage;
    private final VelocityVoltage hoodVelocityVoltage;
    private final NeutralOut shooterBrake;
    private final NeutralOut hoodBrake;

    // Simulation
    private final TalonFXSimState shooterMotorSim;
    private final TalonFXSimState hoodMotorSim;
    
    private final LinearSystem<N1, N1, N1> shooterSystem;
    private final FlywheelSim shooterFlywheelSim;

    private final LinearSystem<N1, N1, N1> hoodSystem;
    private final FlywheelSim hoodFlywheelSim;

    public ShooterSim() {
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
            status = shooterMotor.getConfigurator().apply(ShooterConstants.shooterSimConfigs);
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

        // Simulation devices
        shooterMotorSim = shooterMotor.getSimState();
        shooterMotorSim.setMotorType(MotorType.KrakenX60);
        shooterMotorSim.Orientation = ChassisReference.CounterClockwise_Positive;

        hoodMotorSim = hoodMotor.getSimState();
        hoodMotorSim.setMotorType(MotorType.KrakenX60);
        hoodMotorSim.Orientation = ChassisReference.CounterClockwise_Positive;

        // Flywheel systems and sims
        shooterSystem = LinearSystemId.createFlywheelSystem(
            DCMotor.getKrakenX60(1),
            ShooterConstants.SHOOTER_MOMENT_OF_INERTIA,
            ShooterConstants.SHOOTER_GEAR_REDUCTION
        );
        shooterFlywheelSim = new FlywheelSim(shooterSystem, DCMotor.getKrakenX60(1), 0.0);

        hoodSystem = LinearSystemId.createFlywheelSystem(
            DCMotor.getKrakenX60(1),
            ShooterConstants.HOOD_MOMENT_OF_INERTIA,
            ShooterConstants.HOOD_GEAR_REDUCTION
        );
        hoodFlywheelSim = new FlywheelSim(hoodSystem, DCMotor.getKrakenX60(1), 0.0);
    }

    private void updateVariables() {
        hoodMotorCurrent = hoodFlywheelSim.getCurrentDrawAmps();
        shooterMotorCurrent = shooterFlywheelSim.getCurrentDrawAmps();
        currentHoodVelocity = hoodFlywheelSim.getAngularVelocityRadPerSec();
        currentShooterVelocity = shooterFlywheelSim.getAngularVelocityRadPerSec();
        flyWheelRpm = currentShooterVelocity*60;
        flyWheelRpm /= ShooterConstants.SHOOTER_GEAR_REDUCTION;
    }

    @Override
    public double getHoodCurrent() {
        return hoodMotorCurrent;
    }

    @Override
    public double getShooterCurrent() {
        return shooterMotorCurrent;
    }

    @Override
    public double getShooterVelocity() {
        return currentShooterVelocity;
    }

    @Override
    public double getHoodVelocity() {
        return currentHoodVelocity;
    }

    @Override
    public double getFlyWheelRpm() {
        return flyWheelRpm;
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
    public void setSubsystemPID(double shooterTarget, double hoodTarget) {
        setShooterMotorPID(shooterTarget);
        setHoodMotorPID(hoodTarget);
    }

    @Override
    public void setFlyWheelRPM(double rpm) {
        double rps = rpm / 60.0;
        rps *= ShooterConstants.SHOOTER_GEAR_REDUCTION;
        setShooterMotorPID(rps);
        setHoodMotorPID(rps * ShooterConstants.SHOOTER_TO_HOOD_RATIO);
    }

    private int sampleSize = 1000;
    private double[] shooterInversionValues = new double[sampleSize];
    private double[] hoodInversionValues = new double[sampleSize];
    private int inversionIndex = 0;

    public double sum(double[] values) {
    double sum = 0;
    for (double v : values) {
        sum += v;
    }

    return sum;
}

    @Override
    public void update() {

        if (shooterInversionValues[0] == 0.0) {
            for (int i = 0; i < sampleSize; i++) {
                shooterInversionValues[i] = 1.0;
                hoodInversionValues[i] = 1.0;
            }
        }
        
        shooterMotorSim.setSupplyVoltage(12.0);
        hoodMotorSim.setSupplyVoltage(12.0);

        double shooterInversion = shooterMotor.getClosedLoopError().getValueAsDouble() >= 0 ? 1.0 : -1.0;
        shooterInversionValues[inversionIndex] = shooterInversion;
        
        double hoodInversion = hoodMotor.getClosedLoopError().getValueAsDouble() >= 0 ? 1.0 : -1.0;
        hoodInversionValues[inversionIndex] = hoodInversion;

        inversionIndex = (inversionIndex + 1) % sampleSize;

        double shAvg = sum(shooterInversionValues);
        double hdAvg = sum(hoodInversionValues);
        boolean isShooterInverted = shAvg < sampleSize/2;
        boolean isHoodInverted = hdAvg < sampleSize/2;

        double hoodOutput = hoodMotorSim.getMotorVoltage() * (isHoodInverted ? -1.0 : 1.0);
        double shooterOutput = shooterMotorSim.getMotorVoltage() * (isShooterInverted ? -1.0 : 1.0);

        
        // Update the shooter simulation
        shooterFlywheelSim.setInputVoltage(shooterOutput);
        shooterFlywheelSim.update(0.02);

        // Update the shooter encoder simulation
        shooterMotorSim.setRotorVelocity(shooterFlywheelSim.getAngularVelocityRadPerSec() * ShooterConstants.SHOOTER_GEAR_REDUCTION);

        // Update the hood simulation
        hoodFlywheelSim.setInputVoltage(hoodOutput);
        hoodFlywheelSim.update(0.02);
        
        // Update the hood encoder simulation
        hoodMotorSim.setRotorVelocity(hoodFlywheelSim.getAngularVelocityRadPerSec() * ShooterConstants.HOOD_GEAR_REDUCTION);

        updateVariables();

        SmartDashboard.putNumber("Sim Shooter Output", shooterOutput);
        SmartDashboard.putNumber("Sim Hood Output", hoodOutput);

        SmartDashboard.putString("Hood Motor", hoodMotor.getClosedLoopError().toString() 
                                                                + " " + hoodMotor.getClosedLoopOutput().toString());
        SmartDashboard.putNumber("Shooter Motor", shAvg);

    }
}