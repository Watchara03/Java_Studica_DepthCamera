package frc.robot.subsystems;

// CameraSubsystem.java (เฉพาะส่วนสำคัญ)
import edu.wpi.cscore.MjpegServer;
import edu.wpi.cscore.UsbCamera;
import edu.wpi.cscore.VideoSource;
import edu.wpi.first.cameraserver.CameraServer;

public class CameraStreamer {
    private static boolean started = false;

    public static void start() {
        if (started) return;
        started = true;

        // 1) เปิดกล้อง (index 0) + ให้เปิดค้าง
        UsbCamera cam = CameraServer.getInstance().startAutomaticCapture(0);
        cam.setConnectionStrategy(VideoSource.ConnectionStrategy.kKeepOpen);
        cam.setResolution(640, 480);
        cam.setFPS(15);
        // ถ้ากล้องรองรับ MJPEG จะลื่นขึ้น:
        // cam.setVideoMode(VideoMode.PixelFormat.kMJPEG, 640, 480, 15);

        // 2) ปล่อยสตรีม MJPEG ออกพอร์ต 1181 ชื่อ "raw"
        MjpegServer server = CameraServer.getInstance().addServer("raw", 1181);
        server.setSource(cam);

        System.out.println("[CameraSubsystem] MJPEG at http://<ROBOT_IP>:1181/stream.mjpg");
    }
}
