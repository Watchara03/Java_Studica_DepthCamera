package frc.robot.subsystems;

import edu.wpi.first.networktables.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class FruitDetSubscriber {
    private static NetworkTable table;

    public static void init() {
        NetworkTableInstance inst = NetworkTableInstance.getDefault();
        // บนหุ่น: เป็น server อยู่แล้วโดย WPILib (ถ้าอยากชัวร์)
        // inst.startServer(); // ส่วนใหญ่ไม่ต้องเรียก
        table = inst.getTable("fruit");
    }

    // เรียกทุก ๆ periodic เพื่อลองอ่านค่าล่าสุด
    public static void periodic() {
        int count = (int) table.getEntry("count").getDouble(0);
        SmartDashboard.putNumber("fruit/count", count);

        for (int i = 0; i < count; i++) {
            String name = table.getEntry("det/" + i + "/class").getString("");
            double[] box = table.getEntry("det/" + i + "/box").getDoubleArray(new double[]{});
            double conf = table.getEntry("det/" + i + "/conf").getDouble(0);

            // box = [x, y, w, h, cx, cy]
            if (box.length >= 6) {
                SmartDashboard.putString("fruit/" + i + "/class", name);
                SmartDashboard.putNumber("fruit/" + i + "/cx", box[4]);
                SmartDashboard.putNumber("fruit/" + i + "/cy", box[5]);
                SmartDashboard.putNumber("fruit/" + i + "/conf", conf);
            }
        }
    }
}
