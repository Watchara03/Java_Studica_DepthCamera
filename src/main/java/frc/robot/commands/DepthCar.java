package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandBase;
import edu.wpi.first.wpiutil.math.MathUtil;
import frc.robot.RobotContainer;
import frc.robot.subsystems.DepthCamera;
import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.Sensor;
// import frc.robot.subsystems.VisionFruit;



public class DepthCar  extends CommandBase
{
    //Bring in the Drive Train subsystem
    private static final DriveTrain drive = RobotContainer.driveTrain;
    private static final Sensor sensor = RobotContainer.sensor;
    // private static final VisionFruit visionFruit = RobotContainer.visionFruit;
    private static final DepthCamera depthCamera = RobotContainer.depthCamera;

    private double setpointDistance;
    private double setpointYaw; 
    private String furit; 
    private boolean StopRun = false;
    private double count = 0;; 

    private double currentSpeedY = 0.0; // เพิ่มตัวแปรนี้ไว้เก็บความเร็วปัจจุบัน
    private double speedY = 0.3 ; // กำหนด step ที่จะเพิ่มแต่ละรอบ
    private double speedStep = speedY * 0.04; // กำหนด step ที่จะเพิ่มแต่ละรอบ
    double minSpeed = 0.2;
    private double speedZ = 0.4 ; // กำหนด step ที่จะเพิ่มแต่ละรอบ
    

    //Create two PID Controllers
    PIDController pidYAxis;
    PIDController pidZAxis;

    public DepthCar (String furit)
    {
        this.setpointDistance = setpointDistance;
        this.setpointYaw = setpointYaw;
        this.furit = furit;
        // addRequirements(drive,visionFruit,sensor);

        double epsilonYaw = 1.0 ; 
        double  epsilonDistance = 50;


        // pidYAxis = new PIDController(0.0060,0.07,0.0005);
        pidYAxis = new PIDController(0.0060,0.02,0.0000);
        pidYAxis.setTolerance(epsilonDistance);

        // pidZAxis = new PIDController(0.0120,0.07,0.0005);
        pidZAxis = new PIDController(0.04,0.00500, 0.00017);
        pidZAxis.setTolerance(epsilonYaw);
    }

    @Override
    public void initialize()
    {
        StopRun = false;
        sensor.resetEncoders();
        sensor.resetYaw();
        // visionFruit.Vision_Thread_FruitFull();
        // visionFruit.Vision_Thread_FruitROI("All");
    }

    @Override
    public void execute()
    {
        // SmartDashboard.putString("RunTest", visionFruit.getDetectedFruit());
        // SmartDashboard.putNumber("cxx", visionFruit.getCx());
        // // int cx = vision.getCx();  // ดึงตำแหน่งวัตถุ Green 
        // if (visionFruit.getDetectedFruit().equals(furit)) {
        //     double centerY = 320; // ตำแหน่งเป้าหมายกลางภาพ (แนวแกน X)Apples
    
        //     // ใช้ PID ควบคุมให้ cx เข้าใกล้ centerX
        //     // double ySpeed = -MathUtil.clamp(pidYAxis.calculate(visionFruit.getCx(), centerY), -0.4, 0.4);

        //     drive.Runninggreen(true);
        //     drive.Runningred(false);


            drive.twoWheelMotorControl_June1(MathUtil.clamp(pidZAxis.calculate(sensor.getAngle(), setpointYaw), -speedZ, speedZ), 
                                                    -MathUtil.clamp(pidYAxis.calculate(depthCamera.getpZmm(), 400),  -0.15,0.15));

            
        // } else {
        //     drive.Runninggreen(false);
        //     drive.Runningred(true);
        //     SmartDashboard.putString("RunTest", "Don't Want");
        //     drive.twoWheelMotorControl_June1(0.0,0.0);
        // }
        
    }

    @Override
    public void end (boolean interrupted)
    {
        // visionFruit.StopVision();
        drive.twoWheelMotorControl_June1(0.0,0.0);
        drive.twoWheelMotorControl_June1(0.0,0.0);
        
        while (count <= 20){
            drive.twoWheelMotorControl_June1(0.0,0.0);
            
            count ++; 
            if (count > 20) {
            break;
            }
        }
    }

    @Override
    public boolean isFinished()
    {
        // return pidYAxis.atSetpoint();
        return false;
    }
}