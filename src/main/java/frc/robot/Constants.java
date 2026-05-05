/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean constants. This class should not be used for any other
 * purpose. All constants should be declared globally (i.e. public static). Do
 * not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the constants are needed, to reduce verbosity.
 */
public final class Constants {

    // Motors
    public static final int TITAN_ID = 42;
    public static final int MOTOR_LEFT = 3;
    public static final int MOTOR_RIGHT = 2;

    public static final int MOTOR_EVELATOR2 = 0;
    public static final int MOTOR_EVELATOR1 = 1;

    public static final double R_EVALUTATE = 5.0; // 1.08
    public static final double L_Servo2 = 60; // 1.08

    // Encoder1
    public static final double WHEEL_RADIUS_RIGHT = 62.5; // mm
    // public static final double PULSE_PER_REV_RIGHT = 1464; // 323,1464
    public static final double PULSE_PER_REV_RIGHT = 1952; // 323,1464
    // public static final double PULSE_PER_REV_RIGHT = 1913.725490; // 323,1464
    public static final double GEAR_RATIO_RIGHT = 1 / 1;
    public static final double ENCODER_PULSE_RATIO_RIGHT = PULSE_PER_REV_RIGHT * GEAR_RATIO_RIGHT;
    public static final double DIST_PER_TICK_RIGHT = (Math.PI * 2 * WHEEL_RADIUS_RIGHT) / ENCODER_PULSE_RATIO_RIGHT;

    //Encoder2 
    public static final double WHEEL_RADIUS_LEFT = 62.5; // mm
    // public static final double PULSE_PER_REV_LEFT = 1464; // 323,1464
    public static final double PULSE_PER_REV_LEFT = 1952; // 323,1464
    // public static final double PULSE_PER_REV_LEFT = 1913.725490; // 323,1464
    public static final double GEAR_RATIO_LEFT = 1 / 1;
    public static final double ENCODER_PULSE_RATIO_LEFT = PULSE_PER_REV_LEFT * GEAR_RATIO_LEFT;
    public static final double DIST_PER_TICK_LEFT = (Math.PI * 2 * WHEEL_RADIUS_LEFT) / ENCODER_PULSE_RATIO_LEFT;

    //Encoder3
    public static final double WHEEL_RADIUS_ELEVATOR = 62.5; // mm
    public static final double PULSE_PER_REV_ELEVATOR = 1464; // 323,1464
    // public static final double PULSE_PER_REV_3 = 1913.725490; // 323,1464
    public static final double GEAR_RATIO_ELEVATOR = 1 / 1;
    public static final double ENCODER_PULSE_RATIO_ELEVATOR = PULSE_PER_REV_ELEVATOR * GEAR_RATIO_ELEVATOR;
    public static final double DIST_PER_TICK_ELEVATOR = (Math.PI * 2 * WHEEL_RADIUS_ELEVATOR) / ENCODER_PULSE_RATIO_ELEVATOR;

    public static final double CALIBRATION_LEFT = 1.530343;
    public static final double CALIBRATION_RIGHT = 1.0 ; // 1.08

    /**
     * 
     * INPUT
     * 
     */

    // Swich
    public static final int START_BUTTON = 7;
    public static final int EMERGENCY_BUTTON = 4;
    public static final int STOP_BUTTON = 5;
    public static final int RESET_BUTTON = 6;

    public static final int SW_ELEVATOR1 = 8;
    public static final int SW_ELEVATOR2 = 9;
    // public static final int SW_EVA2_HIGH = 10;
    // public static final int SW_EVA2_LOW = 11;

    

    // Ultrasonic
    public static final int UL_LEFT_TRIG = 2;
    public static final int UL_LEFT_ECHO = 3;
    public static final int UL_RIGHT_TRIG = 0;
    public static final int UL_RIGHT_ECHO = 1;

    // IR
    public static final int IR_LEFT = 0;
    public static final int IR_RIGHT = 1;

    /**
     * 
     * OUTPUT
     * 
     */
    public static final int RUNNING_LED = 12;
    public static final int STOPPED_LED = 13;

    public static final int SERVO_S1 = 2;
    public static final int SERVO_S2 = 3;
    public static final int SERVO_S3_GRIPPER_L = 4;
    public static final int SERVO_S4_GRIPPER_R = 5;
}
