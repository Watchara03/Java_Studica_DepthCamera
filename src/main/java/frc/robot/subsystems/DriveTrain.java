package frc.robot.subsystems;

import com.studica.frc.Servo;
import com.studica.frc.TitanQuad;

import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.wpilibj.DigitalOutput;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.controller.PIDController;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpiutil.math.MathUtil;
import frc.robot.Constants;
import frc.robot.RobotContainer;

import java.util.Map;

public class DriveTrain extends SubsystemBase {
    private static final Sensor sensor = RobotContainer.sensor;

    private final DigitalOutput LedRun;
    private final DigitalOutput LedStop;
    /**
     * Motors
     */
    private TitanQuad motorLeft;
    private TitanQuad motorRight;

    private Servo servo4_Gripper_R;
    private Servo servo3_Gripper_L;
    private Servo servo1;
    private Servo servo2;

    private TitanQuad motor_Evelator1;
    private TitanQuad motor_Evelator2;

    private PIDController DistanceEvalutate;
    private PIDController AngleEvelator;
    private final double epsilonEvalutate = 1;
    private final double speedEvelator_Distance = 0.2;

    private final ShuffleboardTab tab = Shuffleboard.getTab("Drive");

    private final NetworkTableEntry ServoAngle_S1_Check = tab.add("ServoAngle_S1_Check", 0).getEntry();
    private final NetworkTableEntry ServoAngle_S2_Check = tab.add("ServoAngle_S2_Check", 0).getEntry();
    private final NetworkTableEntry ServoAngle_S3_Gripper_L_Check = tab.add("ServoAngle_S3_Gripper_Check", 0)
            .getEntry();
    private final NetworkTableEntry ServoAngle_S4_Gripper_R_Check = tab.add("ServoAngle_S4_Gripper_R_Check", 0)
            .getEntry();

    public DriveTrain() {
        /**
         * Motors 
         */
        motorLeft = new TitanQuad(Constants.TITAN_ID, Constants.MOTOR_LEFT);
        motorRight = new TitanQuad(Constants.TITAN_ID, Constants.MOTOR_RIGHT);

        servo4_Gripper_R = new Servo(Constants.SERVO_S4_GRIPPER_R);
        servo3_Gripper_L = new Servo(Constants.SERVO_S3_GRIPPER_L);
        servo1 = new Servo(Constants.SERVO_S1);
        servo2 = new Servo(Constants.SERVO_S2);

        motor_Evelator1 = new TitanQuad(Constants.TITAN_ID, Constants.MOTOR_EVELATOR1);
        motor_Evelator2 = new TitanQuad(Constants.TITAN_ID, Constants.MOTOR_EVELATOR2);

        LedRun = new DigitalOutput(Constants.RUNNING_LED);
        LedStop = new DigitalOutput(Constants.STOPPED_LED);

        motorLeft.setInverted(false);
        motorRight.setInverted(true);

        DistanceEvalutate = new PIDController(0.025, 0.000005, 0.0005);
        DistanceEvalutate.setTolerance(epsilonEvalutate);

    }

    /**
     * 
     * @param on
     */
    public void Runningred(boolean on) {
        LedStop.set(on);
    }

    /**
     * 
     * @param on
     */
    public void Runninggreen(boolean on) {
        LedRun.set(on);
    }

    /**
     * Sets the servo angle
     * <p>
     * 
     * @param degrees degree to set the servo to, range 0° - 300°
     */

    // ค่าคงที่ที่ควรกำหนดไว้ที่หัวคลาส
    private static final double SPEED_INCREMENT = 1.5; // ค่าความเร็วในการเปลี่ยนแปลงมุม
    private static final double ANGLE_TOLERANCE = 1.0; // ค่าความคลาดเคลื่อนที่ยอมรับได้
    private double currentServoAngle_S1 = 125; // มุมปัจจุบันของเซอร์โว
    private double currentServoAngle_S2 = 160; // มุมปัจจุบันของเซอร์โว

    public boolean setServoAngle_S1(double targetDegrees) {
        double difference = targetDegrees - currentServoAngle_S1;

        if (Math.abs(difference) <= ANGLE_TOLERANCE) {
            currentServoAngle_S1 = targetDegrees;
        }
        if (currentServoAngle_S1 > targetDegrees - ANGLE_TOLERANCE
                && currentServoAngle_S1 <= targetDegrees + ANGLE_TOLERANCE) {
            return true;
        } else {
            double direction = (difference > 0) ? 1 : -1;
            currentServoAngle_S1 += direction * SPEED_INCREMENT;

            if ((direction > 0 && currentServoAngle_S1 > targetDegrees)
                    || (direction < 0 && currentServoAngle_S1 < targetDegrees)) {
                currentServoAngle_S1 = targetDegrees;
            }
        }
        ServoAngle_S1_Check.setDouble(currentServoAngle_S1);
        servo1.setAngle(currentServoAngle_S1);
        return false;
    }

    public boolean setServoAngle_S2(double targetDegrees) {
        double difference = targetDegrees - currentServoAngle_S2;

        if (Math.abs(difference) <= ANGLE_TOLERANCE) {
            currentServoAngle_S2 = targetDegrees;
        }
        if (currentServoAngle_S2 > targetDegrees - ANGLE_TOLERANCE
                && currentServoAngle_S2 <= targetDegrees + ANGLE_TOLERANCE) {
            return true;
        } else {
            double direction = (difference > 0) ? 1 : -1;
            currentServoAngle_S2 += direction * SPEED_INCREMENT;

            if ((direction > 0 && currentServoAngle_S2 > targetDegrees)
                    || (direction < 0 && currentServoAngle_S2 < targetDegrees)) {
                currentServoAngle_S2 = targetDegrees;
            }
        }
        ServoAngle_S2_Check.setDouble(currentServoAngle_S2);
        servo2.setAngle(currentServoAngle_S2);
        return false;
    }

    public void setServo3_Gripper_L(double degrees) {
        ServoAngle_S3_Gripper_L_Check.setDouble(degrees);
        servo3_Gripper_L.setAngle(degrees);
    }

    public void setServo4_Gripper_R(double degrees) {
        ServoAngle_S4_Gripper_R_Check.setDouble(degrees);
        servo4_Gripper_R.setAngle(degrees);
    }

    public void setMotorSpeed_Evelator1(double MotorEve1)

    {
        motor_Evelator1.set(MotorEve1);
    }

    public void setMotorSpeed_Evelator2(double MotorEve2) {
        motor_Evelator2.set(MotorEve2);
    }

    public void setDriveMotorSpeeds(double motorkleftSpeed, double motorrightSpeed) {
        motorLeft.set(motorkleftSpeed);
        motorRight.set(motorrightSpeed);
    }

    /**
     * Controls the two wheel robot
     * 
     * @param x - movement in the x axis
     * @param y - movement in the y axis
     */

    // หน้าหุ่นยนต์แกน Y
    public void twoWheelMotorControl(double x, double y) {

        if( x > 0){
            motorLeft.set(y + (x + (x * 0.5)));
            motorRight.set(y - (x + (x * 0.5)));


        } 
        else if(x < 0 ){
            motorLeft.set(y + (x + (x * 0.6)));
            motorRight.set(y - (x + (x * 0.6)));
        }
        else {
        motorLeft.set(y + x);
        motorRight.set(y - x);
        }

    }

    // หน้าหุ่นยนต์แกน Y
    public void twoWheelMotorControl_June1(double x, double y) {
        
        // motorLeft.set(y + x);
        // motorRight.set(y - x);

        double left = y + x;
        double right = y - x;
        double precLeft = 0.35;
        double precRight = 0.4;
    
        if (y > 0) {
          right = (y + (y * precRight)) - x;
        } else if (y < 0) {
          left = (y - (y * precLeft)) + x;
        }
    
        left = MathUtil.clamp(left, -1.0, 1.0);
        right = MathUtil.clamp(right, -1.0, 1.0);
    

        motorLeft.set(left);
        motorRight.set(right);

    }

    @Override
    public void periodic() {

    }

}