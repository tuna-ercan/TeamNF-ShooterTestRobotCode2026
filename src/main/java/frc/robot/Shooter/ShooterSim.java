package frc.robot.Shooter;

import org.opencv.features2d.FastFeatureDetector;
import static edu.wpi.first.units.Units.*;

import java.time.Period;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.motorcontrol.PWMTalonFX;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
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

    // Simulations
    private final DCMotor shDcMotor = DCMotor.getKrakenX60(1);
    private final LinearSystem<N2, N1, N2> shFlywheelSystem;
    private final DCMotorSim shFlywheelSim;

    private final DCMotor hoodDcMotor = DCMotor.getKrakenX60(1);
    private final LinearSystem<N2, N1, N2> hoodSystem;
    private final DCMotorSim hoodFlywheelSim;


    private static final double kSimLoopPeriod = 0.002; // 2 ms
    private Notifier simNotifier = null;
    private double lastSimTime = 0.0;

    private boolean isSimulationInitialized = false;

    private double kGear = 1.0;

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

        // Flywheel systems and sims
        shFlywheelSystem = LinearSystemId.createDCMotorSystem(
            shDcMotor,
            ShooterConstants.SHOOTER_MOMENT_OF_INERTIA,
            ShooterConstants.SHOOTER_GEAR_REDUCTION);

        shFlywheelSim = new DCMotorSim(shFlywheelSystem, shDcMotor);

        hoodSystem = LinearSystemId.createDCMotorSystem(
            hoodDcMotor,
            ShooterConstants.HOOD_MOMENT_OF_INERTIA,
            ShooterConstants.HOOD_GEAR_REDUCTION);
        hoodFlywheelSim = new DCMotorSim(hoodSystem, hoodDcMotor);

        if (Utils.isSimulation() && useNotif) {
            startSimThread();
        }
    }

    private void updateVariables() {
        hoodMotorCurrent = hoodMotor.getStatorCurrent().getValueAsDouble();
        shooterMotorCurrent = shooterMotor.getStatorCurrent().getValueAsDouble();
        currentHoodVelocity = hoodMotor.getRotorVelocity().getValueAsDouble();
        currentShooterVelocity = shooterMotor.getRotorVelocity().getValueAsDouble();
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
        rps = rps * ShooterConstants.SHOOTER_GEAR_REDUCTION;
        setShooterMotorPID(rps);
        setHoodMotorPID(rps * ShooterConstants.SHOOTER_TO_HOOD_RATIO);
    }

    private final boolean useNotif = false;
    
    @Override
    public void update() {
        if (!isSimulationInitialized && !useNotif) {
            isSimulationInitialized = true;
            shooterMotor.getSimState().Orientation = ChassisReference.CounterClockwise_Positive;
            shooterMotor.getSimState().setMotorType(TalonFXSimState.MotorType.KrakenX60);

            hoodMotor.getSimState().Orientation = ChassisReference.CounterClockwise_Positive;
            hoodMotor.getSimState().setMotorType(TalonFXSimState.MotorType.KrakenX60);
        }
        else if (Utils.isSimulation() && !useNotif) {
            final var shooterSimState = shooterMotor.getSimState();
            final var hoodSimState = hoodMotor.getSimState();

            /* First set the supply voltage of all the devices */
            shooterSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
            hoodSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
            /* Then calculate the new velocity of the simulated flywheel */
            shFlywheelSim.setInputVoltage(shooterSimState.getMotorVoltage());
            shFlywheelSim.update(kSimLoopPeriod);
            hoodFlywheelSim.setInputVoltage(hoodSimState.getMotorVoltage());
            hoodFlywheelSim.update(kSimLoopPeriod);

            /* Apply the new rotor velocity to the motors (before gear ratio) */
            shooterSimState.setRawRotorPosition(
                shFlywheelSim.getAngularPosition().times(ShooterConstants.SHOOTER_GEAR_REDUCTION));

            shooterSimState.setRotorVelocity(
                shFlywheelSim.getAngularVelocity().times(ShooterConstants.SHOOTER_GEAR_REDUCTION));

            hoodSimState.setRawRotorPosition(
                hoodFlywheelSim.getAngularPosition().times(ShooterConstants.HOOD_GEAR_REDUCTION));

            hoodSimState.setRotorVelocity(
                hoodFlywheelSim.getAngularVelocity().times(ShooterConstants.HOOD_GEAR_REDUCTION));

            SmartDashboard.putNumber("Sim Shooter Output", shooterSimState.getMotorVoltage());
            SmartDashboard.putNumber("Sim Hood Output", hoodSimState.getMotorVoltage());

            SmartDashboard.putString("Shooter Motor", shooterMotor.getClosedLoopError().toString() 
                                        + " " + shooterMotor.getClosedLoopOutput().toString()
                                        + " " + shooterMotor.getClosedLoopReference().toString());
            SmartDashboard.putString("Hood Motor", hoodMotor.getClosedLoopError().toString()
                                        + " " + hoodMotor.getClosedLoopOutput().toString()
                                        + " " + hoodMotor.getClosedLoopReference().toString());

            SmartDashboard.putString("Test", (shFlywheelSim.getAngularVelocityRPM()/60) + " " + shooterMotor.getRotorVelocity());

            updateVariables();
        }
    }

    private void startSimThread() {
        simNotifier = new Notifier(() -> {
            double currentTime = Utils.getCurrentTimeSeconds();
            double dt = currentTime - lastSimTime;
            lastSimTime = currentTime;
            
            final var shooterSimState = shooterMotor.getSimState();
            final var hoodSimState = hoodMotor.getSimState();

            /* First set the supply voltage of all the devices */
            shooterSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
            hoodSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
            /* Then calculate the new velocity of the simulated flywheel */
            shFlywheelSim.setInputVoltage(shooterSimState.getMotorVoltage());
            shFlywheelSim.update(dt);
            hoodFlywheelSim.setInputVoltage(hoodSimState.getMotorVoltage());
            hoodFlywheelSim.update(dt);

            /* Apply the new rotor velocity to the motors (before gear ratio) */
            shooterSimState.setRawRotorPosition(
                shFlywheelSim.getAngularPositionRad() * ShooterConstants.SHOOTER_GEAR_REDUCTION);

            shooterSimState.setRotorVelocity(
                shFlywheelSim.getAngularVelocityRadPerSec() * ShooterConstants.SHOOTER_GEAR_REDUCTION);

            hoodSimState.setRawRotorPosition(
                hoodFlywheelSim.getAngularPositionRad() * ShooterConstants.HOOD_GEAR_REDUCTION);

            hoodSimState.setRotorVelocity(
                hoodFlywheelSim.getAngularVelocityRadPerSec() * ShooterConstants.HOOD_GEAR_REDUCTION);

            SmartDashboard.putNumber("Sim Shooter Output", shooterSimState.getMotorVoltage());
            SmartDashboard.putNumber("Sim Hood Output", hoodSimState.getMotorVoltage());

            SmartDashboard.putString("Shooter Motor", shooterMotor.getClosedLoopError().toString() 
                                        + " " + shooterMotor.getClosedLoopOutput().toString()
                                        + " " + shooterMotor.getClosedLoopReference().toString());
            SmartDashboard.putString("Hood Motor", hoodMotor.getClosedLoopError().toString()
                                        + " " + hoodMotor.getClosedLoopOutput().toString()
                                        + " " + hoodMotor.getClosedLoopReference().toString());

            SmartDashboard.putString("Test", shFlywheelSim.getAngularVelocityRadPerSec() + " " + shooterMotor.getRotorVelocity());

            updateVariables();
        });
        lastSimTime = Utils.getCurrentTimeSeconds();
        simNotifier.startPeriodic(kSimLoopPeriod);
    }

}