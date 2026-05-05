package frc.robot.subsystems;

import edu.wpi.cscore.MjpegServer;
import edu.wpi.cscore.UsbCamera;
import edu.wpi.cscore.VideoSource;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class CameraSubsystem extends SubsystemBase {
    private UsbCamera camera;
    private MjpegServer rawServer; // เพิ่ม: เซิร์ฟเวอร์ MJPEG สำหรับพีซี

    public CameraSubsystem() {
        // Start camera in a new thread to not block robot code
        new Thread(() -> {
            camera = CameraServer.getInstance().startAutomaticCapture(); // <-- เหมือนเดิม (Shuffleboard เห็นแน่นอน)
            // ให้กล้องค้างเปิดเสมอ (กันหลุดเชื่อม)
            camera.setConnectionStrategy(VideoSource.ConnectionStrategy.kKeepOpen);

            configureCamera();

            // ===== เพิ่ม: ปล่อยสตรีม MJPEG ให้คอมพิวเตอร์ =====
            // ใช้พอร์ต 1181 (ถ้าชน เปลี่ยนเป็น 1182 ได้)N
            rawServer = CameraServer.getInstance().addServer("raw", 1181);
            rawServer.setSource(camera);

            System.out.println("[CameraSubsystem] MJPEG ready at: http://<ROBOT_IP>:1181/stream.mjpg");
            System.out.println("[CameraSubsystem] Also visible in Shuffleboard via CameraServer (automatic).");
        }).start();
    }

    private void configureCamera() {
        // Basic configuration
        camera.setResolution(160, 120);
        camera.setFPS(30);
        camera.setBrightness(50);

        // Additional settings
        camera.setExposureAuto();       // Set auto exposure
        camera.setWhiteBalanceAuto();   // Set auto white balance

        // ถ้ากล้องรองรับ MJPEG จะลื่นขึ้น (ไม่รองรับก็ข้ามได้)
        // try {
        //     camera.setVideoMode(VideoMode.PixelFormat.kMJPEG, 640, 480, 30);
        // } catch (Throwable ignored) {}
    }

    /**
     * Updates camera settings
     * @param brightness value between 0-100
     * @param exposure value between 0-100
     */
    public void updateSettings(int brightness, int exposure) {
        if (camera != null) {
            camera.setBrightness(brightness);
            camera.setExposureManual(exposure);
        }
    }

    @Override
    public void periodic() {
        // Periodic code here if needed
    }
}
