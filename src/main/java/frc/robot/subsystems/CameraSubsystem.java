package frc.robot.subsystems;

import edu.wpi.cscore.UsbCamera;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class CameraSubsystem extends SubsystemBase {
    private UsbCamera camera;

    public CameraSubsystem() {
        // Start camera in a new thread to not block robot code
        new Thread(() -> {
            camera = CameraServer.getInstance().startAutomaticCapture();
            configureCamera();
        }).start();
    }

    private void configureCamera() {
        // Basic configuration
        camera.setResolution(640, 480);
        camera.setFPS(30);
        camera.setBrightness(50);
        
        // Additional settings
        camera.setExposureAuto(); // Set auto exposure
        camera.setWhiteBalanceAuto(); // Set auto white balance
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