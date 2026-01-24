package frc.robot;

import javax.crypto.interfaces.PBEKey;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.units.measure.Velocity;

public class Constants {

    public static class ShooterConstants {
        public static final int HOOD_MOTOR_CAN_ID = 24;
        public static final int FEEDER_MOTOR_CAN_ID = 25;
        public static final int SHOOTER_MOTOR_CAN_ID = 61;

        public static final double SHOOTER_GEAR_REDUCTION = 1.5;
        public static final double HOOD_GEAR_REDUCTION = 1.0;
        public static final double SHOOTER_TO_HOOD_RATIO = 1.33;

        private static final double SHOOTER_FLYWHEEL_MASS = (0.16 + 0.05*2); // Mass of the flywheel in kg
        private static final double SHOOTER_FLYWHEEL_RADIUS = (4*2.54)/2/100; // Radius of the flywheel in meters
        private static final double HOOD_MASS = 15*20/1000; // Mass of the hood in kg
        private static final double HOOD_RADIUS = (2*2.54)/2/100; // Radius of the hood in meters

        public static final double SHOOTER_MOMENT_OF_INERTIA = 0.0004;//; 0.5*SHOOTER_FLYWHEEL_MASS*Math.pow(SHOOTER_FLYWHEEL_RADIUS, 2); // Moment of inertia of the flywheel
        public static final double HOOD_MOMENT_OF_INERTIA = 0.0004;//; 0.5*HOOD_MASS*Math.pow(HOOD_RADIUS, 2); // Moment of inertia of the hood

        // Motor Configurations
        public static final double SHOOTER_KS = 0.24;
        public static final double SHOOTER_KV = 0.12;
        public static final double SHOOTER_KP = 1;
        public static final double SHOOTER_KI = 0.0;
        public static final double SHOOTER_KD = 0.0; 

        public static final double HOOD_KS = 0.24;
        public static final double HOOD_KV = 0.12;
        public static final double HOOD_KP = 1;
        public static final double HOOD_KI = 0.0;
        public static final double HOOD_KD = 0.0;

        public static final MotorOutputConfigs shooterOutputConfig = new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive);

        public static final Slot0Configs shooterPIDConfigs = new Slot0Configs()
        .withKS(SHOOTER_KS)
        .withKV(SHOOTER_KV)
        .withKP(SHOOTER_KP)
        .withKI(SHOOTER_KI)
        .withKD(SHOOTER_KD);

        public static final VoltageConfigs shooterVoltageConfigs = new VoltageConfigs()
        .withPeakForwardVoltage(8)
        .withPeakReverseVoltage(-8);

        public static final CurrentLimitsConfigs shooterCurrentLimits = new CurrentLimitsConfigs()
        .withSupplyCurrentLimitEnable(true)
        .withSupplyCurrentLimit(20)
        .withStatorCurrentLimit(20);

        public static final TalonFXConfiguration shooterSimConfigs = new TalonFXConfiguration()
                .withSlot0(shooterPIDConfigs)
                .withVoltage(shooterVoltageConfigs)
                .withCurrentLimits(shooterCurrentLimits)
                .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(1.0));

        public static final TalonFXConfiguration shooterConfigs = shooterSimConfigs.clone()
                .withMotorOutput(shooterOutputConfig);


        public static final VelocityVoltage shooterVelocityControl = new VelocityVoltage(0)
                                                                            .withSlot(0)
                                                                            .withEnableFOC(false);

        public static final NeutralOut shooterBrake = new NeutralOut();
        
        public static final Slot0Configs hoodPIDConfigs = new Slot0Configs()
        .withKS(HOOD_KS)
        .withKV(HOOD_KV)
        .withKP(HOOD_KP)
        .withKI(HOOD_KI)
        .withKD(HOOD_KD);
        
        public static final VoltageConfigs hoodVoltageConfigs = new VoltageConfigs()
        .withPeakForwardVoltage(8)
        .withPeakReverseVoltage(-8);

        public static final TalonFXConfiguration hoodConfigs = new TalonFXConfiguration()
                .withSlot0(hoodPIDConfigs)
                .withVoltage(hoodVoltageConfigs)
                .withCurrentLimits(shooterCurrentLimits);

        public static final VelocityVoltage hoodVelocityControl = new VelocityVoltage(0)
                                                                            .withSlot(0)
                                                                            .withEnableFOC(false);
                                                                        
        public static final NeutralOut hoodBrake = new NeutralOut();

    }

    public static class ShooterSimConstants {
        public static final int HOOD_MOTOR_SIM_ID = 4;
        public static final int SHOOTER_MOTOR_SIM_ID = 5;
        
        public static final int SIM_SHOOTER_ENCODER_PORTA = 0;
        public static final int SIM_SHOOTER_ENCODER_PORTB = 1;

        public static final int SIM_HOOD_ENCODER_PORTA = 2;
        public static final int SIM_HOOD_ENCODER_PORTB = 3;

    }
    
    public static class LedConstants {
        public static final int LED_STRIP_PORT = 6;
    }

}
    