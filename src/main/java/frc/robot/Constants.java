package frc.robot;

public class Constants {

    public static class ShooterConstants {
        public static final int HOOD_MOTOR_CAN_ID = 25;
        public static final int FEEDER_MOTOR_CAN_ID = 26;
        public static final int SHOOTER_MOTOR_CAN_ID = 24;

        public static final double SHOOTER_GEAR_REDUCTION = 0.66; // 100:1 gear reduction
        public static final double HOOD_GEAR_REDUCTION = 1.0; // 50:1 gear reduction
        public static final double SHOOTER_TO_HOOD_RATIO = 1.0 ; // 1:1 gear reduction

        private static final double SHOOTER_FLYWHEEL_MASS = (0.16 + 0.05*2); // Mass of the flywheel in kg
        private static final double SHOOTER_FLYWHEEL_RADIUS = (4*2.54)/2/100; // Radius of the flywheel in meters
        private static final double HOOD_MASS = 15*20/1000; // Mass of the hood in kg
        private static final double HOOD_RADIUS = (2*2.54)/2/100; // Radius of the hood in meters

        public static final double SHOOTER_MOMENT_OF_INERTIA = 0.00258064*3;//; 0.5*SHOOTER_FLYWHEEL_MASS*Math.pow(SHOOTER_FLYWHEEL_RADIUS, 2); // Moment of inertia of the flywheel
        public static final double HOOD_MOMENT_OF_INERTIA = 0.00064516*3;//; 0.5*HOOD_MASS*Math.pow(HOOD_RADIUS, 2); // Moment of inertia of the hood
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
    