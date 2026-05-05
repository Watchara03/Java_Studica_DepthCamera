// package frc.robot.subsystems;

// import edu.wpi.first.wpilibj.SerialPort;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj2.command.SubsystemBase;

// public class DepthCameraSubsystem extends SubsystemBase {
//     private final SerialPort serialPort;

//     public DepthCameraSubsystem() {
//         // ตั้งค่าพอร์ต serial สำหรับสื่อสารกับกล้องความลึก
//         // ตรวจสอบว่าใช้พอร์ตที่ถูกต้อง (kUSB1, kUSB2, ฯลฯ)
//         serialPort = new SerialPort(115200, SerialPort.Port.kUSB1);
//     }

//     public double readDepthData() {
//         // อ่านข้อมูลจาก Serial
//         String data = serialPort.readString();
        
//         // แปลงข้อมูลที่อ่านได้เป็นค่าความลึก
//         return parseDepthData(data);
//     }

//     // เพิ่มเมธอด parseDepthData ที่ขาดหายไป
//     private double parseDepthData(String data) {
//         try {
//             // ตัวอย่างการแปลงข้อมูล - ปรับตามรูปแบบข้อมูลจริงจากกล้องของคุณ
//             // สมมติว่าข้อมูลมาอยู่ในรูปแบบ "DIST:123.45" (หน่วยเป็น mm)
//             if (data.startsWith("DIST:")) {
//                 String valueStr = data.substring(5).trim();
//                 return Double.parseDouble(valueStr) / 1000.0; // แปลงเป็นเมตร
//             }
//             return 0.0; // ค่าเริ่มต้นหากไม่สามารถอ่านค่าได้
//         } catch (NumberFormatException e) {
//             SmartDashboard.setDefaultString("Error parsing depth data: " , data);
//             return 0.0;
//         }
//     }

//     @Override
//     public void periodic() {
//         // โค้ดที่ต้องการให้ทำงานเป็นระยะ
//         SmartDashboard.setDefaultNumber("Data", readDepthData());
//     }
// }