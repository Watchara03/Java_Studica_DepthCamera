// package frc.robot.subsystems;

// import org.opencv.core.Mat;

// import java.util.ArrayList;
// import java.util.List;
// import java.util.Map;

// import org.opencv.core.*;
// import org.opencv.imgproc.Imgproc;
// import org.opencv.imgproc.Moments;

// import edu.wpi.cscore.CvSink;
// import edu.wpi.cscore.CvSource;
// import edu.wpi.cscore.UsbCamera;
// import edu.wpi.first.cameraserver.CameraServer;
// import edu.wpi.first.networktables.NetworkTableEntry;
// import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
// import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
// import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj2.command.SubsystemBase;

// public class CameraaTest extends SubsystemBase {
//     private final ShuffleboardTab tab = Shuffleboard.getTab("cut");

//     // HSV Threshold Sliders
//     private final NetworkTableEntry hMin = tab.add("H Min", 0).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 179)).withPosition(0, 0).getEntry();
//     private final NetworkTableEntry hMax = tab.add("H Max", 179).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 179)).withPosition(2, 0).getEntry();
//     private final NetworkTableEntry sMin = tab.add("S Min", 0).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 255)).withPosition(0, 1).getEntry();
//     private final NetworkTableEntry sMax = tab.add("S Max", 255).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 255)).withPosition(2, 1).getEntry();
//     private final NetworkTableEntry vMin = tab.add("V Min", 0).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 255)).withPosition(0, 2).getEntry();
//     private final NetworkTableEntry vMax = tab.add("V Max", 255).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 255)).withPosition(2, 2).getEntry();

//     private final NetworkTableEntry H_Min = tab.add("H_Min", 0).withWidget(BuiltInWidgets.kTextView).withPosition(5, 0).getEntry();
//     private final NetworkTableEntry H_Max = tab.add("H_Max", 0).withWidget(BuiltInWidgets.kTextView).withPosition(6, 0).getEntry();
//     private final NetworkTableEntry S_Min = tab.add("S_Min", 0).withWidget(BuiltInWidgets.kTextView).withPosition(5, 1).getEntry();
//     private final NetworkTableEntry S_Max = tab.add("S_Max", 0).withWidget(BuiltInWidgets.kTextView).withPosition(6, 1).getEntry();
//     private final NetworkTableEntry V_Min = tab.add("V_Min", 0).withWidget(BuiltInWidgets.kTextView).withPosition(5, 2).getEntry();
//     private final NetworkTableEntry V_Max = tab.add("V_Max", 0).withWidget(BuiltInWidgets.kTextView).withPosition(6, 2).getEntry();

//     // ตัวแปรเก็บชื่อสีที่ตรวจพบล่าสุด
//     private volatile String detectedColor = "None";
//     private volatile int cx = 0;
//     private volatile int cy = 0;

//     private Thread visionThread;

//     public CameraaTest() {
//         CutTestcam_Thread();

//     }

//     // Getter สำหรับอ่านชื่อสีจากภายนอก
//     public String getDetectedColor() {
//         return detectedColor;
//     }
//     public int getCx() {
//         return cx;
//     }
//     public int getCy() {
//         return cy;
//     }

//     public void CutTestcam_Thread() {
//         new Thread(() -> {
//             UsbCamera camera = CameraServer.getInstance().startAutomaticCapture();
//             camera.setResolution(640, 480);
//             camera.setFPS(30);
    
//             CvSink cvSink = CameraServer.getInstance().getVideo();
//             CvSource colorStream = CameraServer.getInstance().putVideo("ColorDetect", 640, 480);
//             CvSource maskStream = CameraServer.getInstance().putVideo("Mask", 640, 480);
    
//             Mat source = new Mat();
//             Mat adjusted = new Mat();
//             Mat hsv = new Mat();
//             Mat mask = new Mat();
    
//             // ค่าตั้งต้น brightness/contrast
//             SmartDashboard.putNumber("Brightness", 1.0);
//             SmartDashboard.putNumber("Contrast", 0.0);
    
//             while (!Thread.interrupted()) {
//                 if (cvSink.grabFrame(source) == 0) continue;
    
//                 // ปรับแสงและความคมชัด
//                 double alpha = SmartDashboard.getNumber("Brightness", 1.0);
//                 double beta = SmartDashboard.getNumber("Contrast", 0.0);
    
//                 source.convertTo(adjusted, -1, alpha, beta);
//                 Imgproc.cvtColor(adjusted, hsv, Imgproc.COLOR_BGR2HSV);
    
//                 // อ่านค่าจาก HSV Slider
//                 Scalar lower = new Scalar(hMin.getDouble(0), sMin.getDouble(0), vMin.getDouble(0));
//                 Scalar upper = new Scalar(hMax.getDouble(179), sMax.getDouble(255), vMax.getDouble(255));
    
//                 Core.inRange(hsv, lower, upper, mask);
    
//                 // ใส่ข้อความบนภาพต้นฉบับ
//                 Imgproc.putText(adjusted, "Mask Active", new Point(20, 40),
//                         0, 1.0, new Scalar(0, 255, 255), 2);
    
//                 // แสดงผลภาพ
//                 colorStream.putFrame(adjusted);
//                 maskStream.putFrame(mask);
    
//                 try {
//                     Thread.sleep(30); // ช่วยลดโหลด CPU
//                 } catch (InterruptedException e) {
//                     Thread.currentThread().interrupt();
//                     break;
//                 }
//             }
//         }).start();
//     }
      
//     public void Testcam_Thread() {

//         // หยุด thread 
//         if (visionThread != null && visionThread.isAlive()) {
//             visionThread.interrupt();
//         }

//         visionThread = new Thread(() -> {
//             UsbCamera camera = CameraServer.getInstance().startAutomaticCapture();
//             camera.setResolution(640, 480);
//             camera.setFPS(30);
    
//             CvSink cvSink = CameraServer.getInstance().getVideo();
//             CvSource outputStream = CameraServer.getInstance().putVideo("ColorDetect", 640, 480);
    
//             Mat source = new Mat();
//             Mat adjusted = new Mat();
//             Mat hsv = new Mat();
//             Mat maskRed = new Mat();
//             Mat maskGreen = new Mat();
//             Mat combinedMask = new Mat();
    
//             SmartDashboard.putNumber("Brightness", 1.0);
//             SmartDashboard.putNumber("Contrast", 0.0);
    
//             while (!Thread.interrupted()) {
//                 if (cvSink.grabFrame(source) == 0) continue;
    
//                 double alpha = SmartDashboard.getNumber("Brightness", 1.0);
//                 double beta = SmartDashboard.getNumber("Contrast", 0.0);
//                 source.convertTo(adjusted, -1, alpha, beta);
    
//                 Imgproc.cvtColor(adjusted, hsv, Imgproc.COLOR_BGR2HSV);
    
//                 Scalar lowerRed = new Scalar(0, 120, 70);
//                 Scalar upperRed = new Scalar(10, 255, 255);
//                 Scalar lowerGreen = new Scalar(35, 100, 100);
//                 Scalar upperGreen = new Scalar(85, 255, 255);
    
//                 Core.inRange(hsv, lowerRed, upperRed, maskRed);
//                 Core.inRange(hsv, lowerGreen, upperGreen, maskGreen);
//                 Core.add(maskRed, maskGreen, combinedMask);
    
//                 List<MatOfPoint> contours = new ArrayList<>();
//                 Mat hierarchy = new Mat();
//                 Imgproc.findContours(combinedMask.clone(), contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
    
//                 detectedColor = "None"; // reset ทุก frame
    
//                 for (MatOfPoint contour : contours) {
//                     double area = Imgproc.contourArea(contour);
//                     if (area > 500) {
//                         Rect rect = Imgproc.boundingRect(contour);
//                         Imgproc.rectangle(adjusted, rect.tl(), rect.br(), new Scalar(0, 255, 0), 2);
    
//                         Moments moments = Imgproc.moments(contour);
//                         if (moments.get_m00() != 0) {
//                             cx = (int) (moments.get_m10() / moments.get_m00());
//                             cy = (int) (moments.get_m01() / moments.get_m00());
    
//                             Imgproc.circle(adjusted, new Point(cx, cy), 5, new Scalar(255, 0, 0), -1);
//                             Imgproc.putText(adjusted, "cx: " + cx + ", cy: " + cy, new Point(cx + 10, cy),
//                                     0, 0.6, new Scalar(255, 255, 0), 2);
    
//                             SmartDashboard.putNumber("cx", cx);
//                             SmartDashboard.putNumber("cy", cy);
    
//                             // ตรวจสีที่ตำแหน่ง centroid
//                             double[] pixel = hsv.get(cy, cx);
//                             if (pixel != null && pixel.length >= 3) {
//                                 double h = pixel[0];
//                                 if (h >= lowerRed.val[0] && h <= upperRed.val[0]) {
//                                     detectedColor = "Red";
//                                 } else if (h >= lowerGreen.val[0] && h <= upperGreen.val[0]) {
//                                     detectedColor = "Green";
//                                 }
//                             }
//                         }
//                     }
//                 }
    
//                 Imgproc.putText(adjusted, "Detected: " + detectedColor, new Point(20, 40),
//                         0, 1.0, new Scalar(0, 255, 255), 2);
    
//                 outputStream.putFrame(adjusted);
//                 SmartDashboard.putString("Detected Color", detectedColor);
    
//                 try {
//                     Thread.sleep(30); // ลดโหลด CPU
//                 } catch (InterruptedException e) {
//                     Thread.currentThread().interrupt();
//                     break;
//                 }
//             }
//         });
//         visionThread.start();
//     }
   
//     public void StopVision() {
//         if (visionThread != null && visionThread.isAlive()) {
//             visionThread.interrupt();
//         }
//     }
//     @Override
//     public void periodic() {
//         H_Min.setDouble(hMin.getDouble(0));
//         H_Max.setDouble(hMax.getDouble(179));
//         S_Min.setDouble(sMin.getDouble(0));
//         S_Max.setDouble(sMax.getDouble(255));
//         V_Min.setDouble(vMin.getDouble(0));
//         V_Max.setDouble(vMax.getDouble(255));
//         // ยังไม่ต้องใส่อะไร
//     }

// }
