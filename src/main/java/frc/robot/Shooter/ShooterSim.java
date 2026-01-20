package frc.robot.Shooter;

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
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.ShooterSimConstants;

public class ShooterSim implements ShooterStructure
{
    // Motor Values
    private double currentShooterRpm;
    private double currentHoodRpm;
    private double shooterMotorCurrent;
    private double hoodMotorCurrent;
    private double flyWheelRpm;

    // PID
    private final PIDController shooterPID;
    private final PIDController hoodPID;

    // Simulation
    private final PWMSim shooterMotorSim;
    private final EncoderSim shooterEncoderSim;

    private final PWMSim hoodMotorSim;
    private final EncoderSim hoodEncoderSim;
    
    private final LinearSystem<N1, N1, N1> shooterSystem;
    private final FlywheelSim shooterFlywheelSim;

    private final LinearSystem<N1, N1, N1> hoodSystem;
    private final FlywheelSim hoodFlywheelSim;

    public ShooterSim() {
        // Motor values
        currentShooterRpm = 0.0;
        currentHoodRpm = 0.0;
        shooterMotorCurrent = 0.0;
        hoodMotorCurrent = 0.0;
        flyWheelRpm = 0.0;

        // PID controllers
        shooterPID = new PIDController(0.0002, 0.0, 0.0);
        hoodPID = new PIDController(0.0002, 0.0, 0.0);

        // Simulation devices
        shooterMotorSim = new PWMSim(new PWMTalonFX(ShooterSimConstants.SHOOTER_MOTOR_SIM_ID));
        shooterEncoderSim = new EncoderSim(
            new Encoder(ShooterSimConstants.SIM_SHOOTER_ENCODER_PORTA, ShooterSimConstants.SIM_SHOOTER_ENCODER_PORTB)
        );

        hoodMotorSim = new PWMSim(new PWMTalonFX(ShooterSimConstants.HOOD_MOTOR_SIM_ID));
        hoodEncoderSim = new EncoderSim(
            new Encoder(ShooterSimConstants.SIM_HOOD_ENCODER_PORTA, ShooterSimConstants.SIM_HOOD_ENCODER_PORTB)
        );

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
        currentHoodRpm = hoodFlywheelSim.getAngularVelocityRadPerSec() * 60.0 / (2.0 * Math.PI);
        currentShooterRpm = shooterFlywheelSim.getAngularVelocityRadPerSec() * 60.0 / (2.0 * Math.PI);
        flyWheelRpm = currentShooterRpm/ShooterConstants.SHOOTER_GEAR_REDUCTION;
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
    public double getShooterRpm() {
        return currentShooterRpm;
    }

    @Override
    public double getHoodRpm() {
        return currentHoodRpm;
    }

    @Override
    public double getFlyWheelRpm() {
        return flyWheelRpm;
    }

    @Override
    public void setShooterMotor(double power) {
        shooterMotorSim.setSpeed(power);
    }

    @Override
    public void setHoodMotor(double power) {
        hoodMotorSim.setSpeed(power);
    }

    @Override
    public void setSubsystem(double shooterPower, double hoodPower) {
        setShooterMotor(shooterPower);
        setHoodMotor(hoodPower);
    }

    @Override
    public void setShooterMotorPID(double target) {
        double output = shooterPID.calculate(getShooterRpm(), target);
        setShooterMotor(output);
    }

    @Override
    public void setHoodMotorPID(double target) {
        double output = hoodPID.calculate(getHoodRpm(), target);
        setHoodMotor(output);
    }

    @Override
    public void setSubsystemPID(double shooterTarget, double hoodTarget) {
        setShooterMotorPID(shooterTarget);
        setHoodMotorPID(hoodTarget);
    }


    @Override
    public void update() {
        // Update the shooter simulation
        shooterFlywheelSim.setInput(shooterMotorSim.getSpeed() * RobotController.getBatteryVoltage());
        shooterFlywheelSim.update(0.02);

        // Update the shooter encoder simulation
        shooterEncoderSim.setRate(shooterFlywheelSim.getAngularVelocityRadPerSec());

        // Update the hood simulation
        hoodFlywheelSim.setInput(hoodMotorSim.getSpeed() * RobotController.getBatteryVoltage());
        hoodFlywheelSim.update(0.02);

        // Update the hood encoder simulation
        hoodEncoderSim.setRate(hoodFlywheelSim.getAngularVelocityRadPerSec());

        updateVariables();
    }
}
