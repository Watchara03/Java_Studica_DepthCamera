package frc.robot.subsystems;

import java.util.Map;

import com.kauailabs.navx.frc.AHRS;
import com.studica.frc.Lidar;
import com.studica.frc.Servo;
import com.studica.frc.TitanQuad;
import com.studica.frc.TitanQuadEncoder;

import org.opencv.core.Mat;

import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.SPI;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.Ultrasonic;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotContainer;

public class Sensor extends SubsystemBase {

    private static final DriveTrain drive = RobotContainer.driveTrain;

    private final boolean Debugja = true;

    /**
     * Switch //
     */
    private final DigitalInput SW_Start;
    private final DigitalInput SW_Emmer;
    private final DigitalInput SW_Reset;
    private final DigitalInput SW_Stop;

    // private final DigitalInput SW_Eva2_high;
    // private final DigitalInput SW_Eva2_low;
    private final DigitalInput SW_Elevator1;
    private final DigitalInput SW_Elevator2;

    /**
     * 
     * Encoder
     */
    private final TitanQuadEncoder LeftMotorEncoder;
    private final TitanQuadEncoder RightMotorEncoder;
    private final TitanQuadEncoder MotorEncoder_Elevator2;
    private final TitanQuadEncoder MotorEncoder_Elevator1;

    /**
     * IMU
     */
    private final AHRS navx;

    /**
     * Ultrasound
     */
    private final Ultrasonic Ul_right;
    private Ultrasonic Ul_left;

    /**
     * IR Sersor
     */
    private final AnalogInput IR_right;
    private AnalogInput IR_left;

    /**
     * Shufflboard
     */
    private final ShuffleboardTab tab = Shuffleboard.getTab("Sensor");
    private final NetworkTableEntry swStart = tab.add("Start", false).getEntry();
    private final NetworkTableEntry SwEmmer = tab.add("Emmer", false).getEntry();
    private final NetworkTableEntry swReset = tab.add("Reset", false).getEntry();
    private final NetworkTableEntry SwStop = tab.add("Stop", false).getEntry();

    private NetworkTableEntry Sw_Elevator2 = tab.add("SW_Elevator2", false).getEntry();
    private NetworkTableEntry Sw_Elevator1 = tab.add("SW_Elevator1", false).getEntry();

    private final NetworkTableEntry Value_Ul_Right = tab.add("Ultrasound_Right", 0).getEntry();
    private final NetworkTableEntry Value_Ul_Left = tab.add("Ultrasound_Left", 0).getEntry();
    private final NetworkTableEntry Value_Ul_Error = tab.add("Value_Ul_Error", 0).getEntry();

    private final NetworkTableEntry Value_Ir_Right = tab.add("IR Sensor_Right", 0).getEntry();
    private final NetworkTableEntry Value_Ir_Left = tab.add("IR Sensor_Left", 0).getEntry();
    private final NetworkTableEntry Value_Ir_Error = tab.add("Value_Ir_Error", 0).getEntry();

    private final NetworkTableEntry ValueAngle = tab.add("Angle", 0).getEntry();
    private final NetworkTableEntry navx_angle = tab.add("navx_angle", 0).getEntry();

    private final NetworkTableEntry EncoderLeft = tab.add("EncoderLeft", 0).getEntry();
    private final NetworkTableEntry EncoderRight = tab.add("EncoderRight", 0).getEntry();
    private final NetworkTableEntry AverageEncoderY = tab.add("AverageEncoderY", 0).getEntry();
    private final NetworkTableEntry getCALIBRATION_LEFT = tab.add("getCALIBRATION_LEFT", 0).getEntry();
    private final NetworkTableEntry getCALIBRATION_RIGHT = tab.add("getCALIBRATION_RIGHT", 0).getEntry();


    private final NetworkTableEntry DistanceElevator2 = tab.add("DistanceElevator2", 0).getEntry();

    private final NetworkTableEntry DistanceElevator1 = tab.add("DistanceElevator1", 0).getEntry();

    private NetworkTableEntry keepDistance = tab.add("keepDistance", false).getEntry();
    private NetworkTableEntry UltraDistance = tab.add("UltraDistance", 0).getEntry();
    private NetworkTableEntry IRDistance = tab.add("IRDistance", 0).getEntry();
    private NetworkTableEntry MiddleWay = tab.add("MiddleWay", 0).getEntry();






    public Sensor() {

        LeftMotorEncoder = new TitanQuadEncoder(new TitanQuad(Constants.TITAN_ID, Constants.MOTOR_LEFT),
                Constants.MOTOR_LEFT, Constants.DIST_PER_TICK_LEFT);
        RightMotorEncoder = new TitanQuadEncoder(new TitanQuad(Constants.TITAN_ID, Constants.MOTOR_RIGHT),
                Constants.MOTOR_RIGHT, Constants.DIST_PER_TICK_RIGHT);
                
                MotorEncoder_Elevator2 = new TitanQuadEncoder(new TitanQuad(Constants.TITAN_ID, Constants.MOTOR_EVELATOR2),
                        Constants.MOTOR_EVELATOR2, Constants.DIST_PER_TICK_RIGHT);
                MotorEncoder_Elevator1 = new TitanQuadEncoder(new TitanQuad(Constants.TITAN_ID, Constants.MOTOR_EVELATOR1),
                        Constants.MOTOR_EVELATOR1, Constants.DIST_PER_TICK_ELEVATOR);
        RightMotorEncoder.setReverseDirection();

        Ul_right = new Ultrasonic(Constants.UL_RIGHT_TRIG, Constants.UL_RIGHT_ECHO);
        IR_right = new AnalogInput(Constants.IR_RIGHT);

        Ul_left = new Ultrasonic(Constants.UL_LEFT_TRIG, Constants.UL_LEFT_ECHO);
        IR_left = new AnalogInput(Constants.IR_LEFT);

        // ** IMU */
        navx = new AHRS(SPI.Port.kMXP);

        // **Swith */
        SW_Start = new DigitalInput(Constants.START_BUTTON);
        SW_Emmer = new DigitalInput(Constants.EMERGENCY_BUTTON);
        SW_Reset = new DigitalInput(Constants.RESET_BUTTON);
        SW_Stop = new DigitalInput(Constants.STOP_BUTTON);

        SW_Elevator1 = new DigitalInput(Constants.SW_ELEVATOR1);
        SW_Elevator2 = new DigitalInput(Constants.SW_ELEVATOR2);

    }




    public boolean getSwitchStart() {
        return !SW_Start.get() == true; // ! revert value
    }

    public boolean getSwitchEmergency() {
        return !SW_Emmer.get() == true;
    }

    public boolean getSwitchReset() {
        return !SW_Reset.get() == true;
    }

    public boolean getSwitchStop() {
        return !SW_Stop.get() == true;
    }


    public boolean getLimit_Elevator1() {
        return !SW_Elevator1.get() == true;
    }

    public double getYaw() {
        return navx.getYaw();
    }

    public double getAngle() {
        return navx.getAngle();
    }

    public void resetYaw() {
        navx.zeroYaw();
    }

    public double getLeftEncoder() {
        return (LeftMotorEncoder.getEncoderDistance() * Constants.CALIBRATION_LEFT);
    }

    public double getRightEncoder() {
        return (RightMotorEncoder.getEncoderDistance() * Constants.CALIBRATION_RIGHT);
    }

    public double getAverageEncoderY() {
        return (getLeftEncoder() + (getRightEncoder())) / 2;
    }

    private boolean keepDistanceState = false;

    public boolean Keepdistance(boolean state) {
        keepDistance.setBoolean(state);
        this.keepDistanceState = state;
        return state;
    }

    public boolean isKeepDistanceEnabled() {
        return this.keepDistanceState;
    }

    
    public double getEncoderElevator1() {
        return MotorEncoder_Elevator1.getEncoderDistance();
    }

    public double getEncoderElevator2() {
        return MotorEncoder_Elevator2.getEncoderDistance();
    }


    public double getDistanceElevator1() {

        final double distace_evalutate = (((getEncoderElevator1() / 320) * 360) * Math.PI / 180) * Constants.R_EVALUTATE; 
        return distace_evalutate;
    }
    public double getDistanceElevator2() {

        final double distace_evalutate = (((getEncoderElevator2() / 320) * 360) * Math.PI / 180) * Constants.R_EVALUTATE;
        return distace_evalutate;
    }


    public void resetEncoders() {
        LeftMotorEncoder.reset();
        RightMotorEncoder.reset();
    }





    public void resetDistance_Elevator() {
        if (getLimit_Elevator1()) {
            MotorEncoder_Elevator1.reset();
        }
    }



    // private boolean active = false;

    // public void Reset_angle() {
    //     if ((getSwitchReset()) && !active) {

    //         if (getLimit_Elevator1()) {
    //             drive.setMotorSpeed_Evelator1(-0.2);
    //         } else {
    //             drive.setMotorSpeed_Evelator1(0);
    //             active = false;
    //         }
    //     }
    // }

    // Create an accessor method ค่าระหว่าง 0 - 100 (ช่วงข้อมูลที่ถูกต้องคือ 10cm -
    // 80cm)
    public double getIRDistance_Right() {
        return (Math.pow(IR_right.getAverageVoltage(), -1.2045) * 27.726) * 10;
    }
    
    public double getIRDistance_Left() {
        return (Math.pow(IR_left.getAverageVoltage(), -1.2045) * 27.726) * 10;
    }
    
    public double getValue_Ir_Error() {
        return ((getIRDistance_Left() / 10) - (getIRDistance_Right() / 10));
    }
    
    public double getSonicDistance_Left() {
        Ul_left.ping();
        Timer.delay(0.005);
        return Ul_left.getRangeMM();
    }
    
        public double getSonicDistance_Right() {
            Ul_right.ping();
            Timer.delay(0.005);
            return Ul_right.getRangeMM();
        }

    public double getValue_Ul_Error(){
        return (getSonicDistance_Left() / 10) - (getSonicDistance_Right() / 10);
    }

    private double Ultra;
    public double getULDistacnce(){

        if(getSonicDistance_Left() < getSonicDistance_Right()){
            Ultra = getSonicDistance_Left() ;
        }
        else{
            Ultra = getSonicDistance_Right() ;
        }

        return Ultra ;
    }

    private double IR;
    public double getIRDistance(){

        if(getIRDistance_Left() < getIRDistance_Right()){
            IR = getIRDistance_Left() ;
        }
        else{
            IR = getIRDistance_Right() ;
        }

        return IR ;
    }

    public double getMiddle(){
        return  (getSonicDistance_Left() - getIRDistance_Left()) - 50;
    }

    public double getCALIBRATION_LEFT(){
        return (-RightMotorEncoder.getRaw()) / LeftMotorEncoder.getRaw() ;
    }
    
    public double getCALIBRATION_RIGHT(){
        return LeftMotorEncoder.getRaw() / (-RightMotorEncoder.getRaw());
    }









    @Override
    public void periodic() {

        /**
         * 
         * INPUT
         * 
         */

        if (Debugja){
        swStart.setBoolean(getSwitchStart());
        SwEmmer.setBoolean(getSwitchEmergency());
        swReset.setBoolean(getSwitchReset());
        SwStop.setBoolean(getSwitchStop());

        Sw_Elevator1.setBoolean(getLimit_Elevator1());

        Value_Ir_Left.setDouble(getIRDistance_Left());
        Value_Ir_Right.setDouble(getIRDistance_Right());
        Value_Ir_Error.setDouble(getValue_Ir_Error());
        
        Value_Ul_Right.setDouble(getSonicDistance_Right());
        Value_Ul_Left.setDouble(getSonicDistance_Left());
        Value_Ul_Error.setDouble(getValue_Ul_Error());


        ValueAngle.setDouble(getYaw());
        navx_angle.setDouble(getAngle());


        EncoderLeft.setDouble(LeftMotorEncoder.getRaw());
        EncoderRight.setDouble(-RightMotorEncoder.getRaw());

        // EncoderLeft.setDouble(getLeftEncoder());
        // EncoderRight.setDouble(getRightEncoder());
        AverageEncoderY.setDouble(getAverageEncoderY());

        DistanceElevator2.setDouble(getDistanceElevator2());
        DistanceElevator1.setDouble(getDistanceElevator1());
        UltraDistance.setDouble(getULDistacnce());

        MiddleWay.setDouble(getMiddle());
        getCALIBRATION_LEFT.setDouble(getCALIBRATION_LEFT());
        getCALIBRATION_RIGHT.setDouble(getCALIBRATION_RIGHT());


        IRDistance.setDouble(getIRDistance());
        }
        
        
        resetDistance_Elevator();

    }



}
