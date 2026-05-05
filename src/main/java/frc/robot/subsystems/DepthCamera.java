package frc.robot.subsystems;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// Imports
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.orbbec.obsensor.*;

// ที่หัวไฟล์
import edu.wpi.cscore.UsbCamera;
import edu.wpi.first.cameraserver.CameraServer;

public class DepthCamera extends SubsystemBase
{
    /**
     * Object Declarations
     */
    private OBContext obContext;
    private final Object pipeLock = new Object();
    private Pipeline pipeline;
    private Thread visionThread;
    private UsbCamera usbCam;

    public int PZMM = 0;

    private int chosenUsbIndex = 0; // เลือกกล้องตัวที่เท่าไร

    // === [ADD] Camera calibration parameters (ใส่ค่าจริงของคุณภายหลัง) ===
    // Intrinsics ของ Depth (placeholder)
    private double fx_d = 570.0, fy_d = 570.0, cx_d = 320.0, cy_d = 240.0;
    // Intrinsics ของ Color (ต้องตรงกับภาพสีที่ VisionFruit ใช้—placeholder)
    private double fx_c = 580.0, fy_c = 580.0, cx_c = 320.0, cy_c = 240.0;
    // Extrinsics Depth->Color (R 3x3, t 3x1) — placeholder
    private double[][] R_dc = new double[][]{
        {1,0,0},
        {0,1,0},
        {0,0,1}
    };
    private double[] t_dc = new double[]{0,0,0}; // mm

    // === [ADD] holder สำหรับผลลัพธ์ mapping ===
    private static class PixelDepthResult {
        final int ux, uy;   // พิกเซลบนเฟรม depth
        final double zMm;   // ระยะ (มม.)
        PixelDepthResult(int u, int v, double z) { ux = u; uy = v; zMm = z; }
    }

    /**
     * Subsystem Constructor
     */
    public DepthCamera()
    {
        initCamera();
    }

    /**
     * Setup the Orbbec SDK and register the device connection status callback
     */
    private void initCamera()
    {

        // SmartDashboard.putNumber("Depth/Px", 0);
        // SmartDashboard.putNumber("Depth/Py", 0);

        // double cx = VisionFruit.cx_py;
        // double cy = VisionFruit.cy_py;

        // SmartDashboard.putNumber("Depth/Px", cx);
        // SmartDashboard.putNumber("Depth/Py", cy);
        // Init ObContext and regist the device status listnener
        obContext = new OBContext(new DeviceChangedCallback(){
            @Override
            public void onDeviceAttach(DeviceList deviceList)
            {
                // New devices attached
                // init the pipeline
                initPipeline(deviceList);
                startStreams();
                // startUsbColorStream();
            }

            @Override
            public void onDeviceDetach(DeviceList deviceList)
            {
                // Devices detached
                // Release the pipeline when the device is detached
                stopStreams();
                deInitPipeline();

                // Release the device list.
                deviceList.close();
            }
        });

        DeviceList deviceList = obContext.queryDevices();
        if (null != deviceList)
        {
            if (deviceList.getDeviceCount() > 0)
            {
                initPipeline(deviceList);
                startStreams();
            }
            deviceList.close();
        }
    }

    /**
     * Release the cameara when not used anymore
     */
    private void destroyCamera()
    {
        try 
        {
            if (null != obContext)
            {
                obContext.close();
                obContext = null;
            }
        } 
        catch(Exception e)
        {
            e.printStackTrace();
        }
    }

    /**
     * Init the pipeline
     * 
     * @param deviceList new attached device list
     */
    private void initPipeline(DeviceList deviceList)
    {
        synchronized(pipeLock) 
        {
            if (null != pipeline)
            {
                pipeline.close();
            }

            // Create the new attached device, default for index 0
            try(Device device = deviceList.getDevice(0))
            {
                pipeline = new Pipeline(device);
            }
            catch(Exception e)
            {
                e.printStackTrace();
            }
        }
    }

    /**
     * Release the pipeline
     */
    private void deInitPipeline()
    {
        synchronized(pipeLock)
        {
            try
            {
                if (null != pipeline)
                {
                    pipeline.close();
                    pipeline = null;
                }
            }
            catch (Exception e)
            {
                e.printStackTrace();
            }
        }
    }

    /**
     * Start streams, this function shows for streams config and starting streams by pipeline
     */
    public void startStreams()
    {
        synchronized(pipeLock)
        {
            if (null == pipeline)
            {
                System.out.println("Camera Failed! No device connected!");
                return;
            }

            // Create the config for starting streams
            Config config = new Config();

            // Config for depth stream.
            try (StreamProfileList depthProfileList = pipeline.getStreamProfileList(SensorType.DEPTH)) 
            {
                VideoStreamProfile depthProfile = depthProfileList.getStreamProfile(0).as(StreamType.VIDEO);
                if (null == depthProfile) 
                {
                    throw new OBException("get depth stream profile failed, no matched depth stream profile!");
                }
                printVideoStreamProfile(depthProfile, SensorType.DEPTH);
                config.enableStream(depthProfile);
                depthProfile.close();
            } 
            catch(Exception e) 
            {
                e.printStackTrace();
            }

            // Config for ir stream.
            try (StreamProfileList irProfileList = pipeline.getStreamProfileList(SensorType.IR)) 
            {
                VideoStreamProfile irProfile = irProfileList.getStreamProfile(0).as(StreamType.VIDEO);
                if (null == irProfile) 
                {
                    throw new OBException("get ir stream profile failed, no matched ir streamm profile!");
                }
                printVideoStreamProfile(irProfile, SensorType.IR);
                config.enableStream(irProfile);
                irProfile.close();
            } 
            catch(Exception e) 
            {
                e.printStackTrace();
            }

            // ตัวอย่าง: ถ้าจะเปิด hardware align (ถ้ารุ่น/SDK รองรับ)
            // config.setAlignMode(AlignMode.ALIGN_D2C_HW_ENABLE);

            try
            {
                pipeline.start(config, new FrameSetCallback()
                {
                    @Override
                    public void onFrameSet(FrameSet frameSet) 
                    {
                        // process the frame set
                        processFrameSet(frameSet);
                        frameSet.close();
                    }
                });
                config.close();
            }
            catch (Exception e)
            {
                e.printStackTrace();
            }
        }
    }

    public void startUsbColorStream() {
        if (visionThread != null && visionThread.isAlive()) return;
        visionThread = new Thread(() -> {
            usbCam = CameraServer.getInstance().startAutomaticCapture(chosenUsbIndex);
            usbCam.setResolution(640, 480);
            usbCam.setFPS(30);
            try { Thread.sleep(Long.MAX_VALUE); } catch (InterruptedException ie) {}
        });
        visionThread.setDaemon(true);
        visionThread.start();
    }

    /**
     * Stop all the steams.
     */
    public void stopStreams()
    {
        synchronized(pipeLock)
        {
            try
            {
                if (null != pipeline)
                {
                    pipeline.stop();
                }
            }
            catch (Exception e)
            {
                e.printStackTrace();
            }
        }
    }

    public void stopUsbColorStream() {
        if (visionThread != null) {
            visionThread.interrupt();
            visionThread = null;
        }
        usbCam = null;
    }

    /**
     * Print the video stream profile's information
     * 
     * @param vsp video stream profile
     */
    private void printVideoStreamProfile(VideoStreamProfile vsp, SensorType type)
    {
        StringBuilder sb = new StringBuilder()
        .append(" StreamType: " + vsp.getType() + "\n")
        .append(" Width: " + vsp.getWidth() + "\n")
        .append(" Height: " + vsp.getHeight() + "\n")
        .append(" FrameRate: " + vsp.getFrameRate() + "\n")
        .append(" Format: " + vsp.getFormat() + "\n");
        if (type == SensorType.COLOR)
            SmartDashboard.putString("Video Stream Profile Color", sb.toString());
        if (type == SensorType.DEPTH)
            SmartDashboard.putString("Video Stream Profile Depth", sb.toString());
        if (type == SensorType.IR)
            SmartDashboard.putString("Video Stream Profile IR", sb.toString());
    }

    /**
     * Print the video frame's information
     * 
     * @param vf video frame
     */
    private void printVideoFrame(VideoFrame vf, SensorType type)
    {
        StringBuilder sb = new StringBuilder()
        .append("FrameType: " + vf.getStreamType() + "\n")
        .append(" Width: " + vf.getWidth() + "\n")
        .append(" Height: " + vf.getHeight() + "\n")
        .append(" Format: " + vf.getFormat() + "\n")
        .append(" Index: " + vf.getFrameIndex() + "\n")
        .append(" Timestamp: " + vf.getTimeStamp() + "\n")
        .append(" SysTimestamp: " + vf.getSystemTimeStamp() + "\n");
        if (type == SensorType.COLOR)
            SmartDashboard.putString("Video Frame Color", sb.toString());
        if (type == SensorType.DEPTH)
            SmartDashboard.putString("Video Frame Depth", sb.toString());
        if (type == SensorType.IR)
            SmartDashboard.putString("Video Frame IR", sb.toString());
    }

    // === [REPLACE] processDepthFrame: ใช้ cx,cy จาก VisionFruit -> map เป็น (dx,dy) บน depth -> อ่าน Z ===
    private void processDepthFrame(DepthFrame frame) {
        int width  = frame.getWidth();
        int height = frame.getHeight();

        // พิกัดจาก VisionFruit (ต้องส่งขึ้น SmartDashboard/NT ในชื่อ key นี้)
        int targetCx = (int) Math.round(SmartDashboard.getNumber("VisionFruit/cx", -1));
        int targetCy = (int) Math.round(SmartDashboard.getNumber("VisionFruit/cy", -1));

        // Fallback ถ้า VisionFruit ยังไม่ส่งค่า
        // int fallbackX = (int) Math.round(SmartDashboard.getNumber("Depth/Px", width  / 2.0));
        // int fallbackY = (int) Math.round(SmartDashboard.getNumber("Depth/Py", height / 2.0));

        int fallbackX = (int)Math.round((0.737 * (SmartDashboard.getNumber("Depth/Px", width/2 )) + 65.0));
        int fallbackY = (int)Math.round((0.709 * (SmartDashboard.getNumber("Depth/Py", height/2 )) - 0.5));

        fallbackX = Math.max(0, Math.min(width  - 1, fallbackX));
        fallbackY = Math.max(0, Math.min(height - 1, fallbackY));

        // อ่านข้อมูล depth frame เป็น byte[] (Z16)
        byte[] frameData = new byte[frame.getDataSize()];
        frame.getData(frameData);

        // ถ้า VisionFruit ยังไม่มีพิกัด -> อ่าน Z จาก fallback แล้วจบ
        if (targetCx < 0 || targetCy < 0) {
            int pZmm = getZmmAt(frameData, width, height, fallbackX, fallbackY);
            if (pZmm <= 0) {
                SmartDashboard.putString("Data: ", "No depth at (" + fallbackX + "," + fallbackY + ")");
                return;
            }
            double fov_w = 79.0, fov_h = 62.0; // องศา FOV ของ depth (ตัวอย่าง)
            double theta_w = (fov_w / (double) width)  * (fallbackX - (width  / 2.0));
            double theta_h = (fov_h / (double) height) * (fallbackY - (height / 2.0));
            double pX = pZmm * Math.tan(Math.toRadians(theta_w));
            double pY = pZmm * Math.tan(Math.toRadians(theta_h));
            double pZ = pZmm;

            SmartDashboard.putString("Data: ",
                "x: " + Math.round(pX) + "mm, y: " + Math.round(pY) + "mm, z: " + pZ + "mm @(" + fallbackX + "," + fallbackY + ")");
            SmartDashboard.putNumber("Depth/PointZ_mm", pZmm);
            PZMM = pZmm;
            SmartDashboard.putNumber("Depth/PointZ_m", pZmm / 1000.0);
            SmartDashboard.putNumber("Depth/dx", fallbackX);
            SmartDashboard.putNumber("Depth/dy", fallbackY);
            return;
        }

        // มี cx,cy แล้ว: ทำ mapping depth->color หา (dx,dy) บน depth ที่ฉายทับ (cx,cy)
        PixelDepthResult res = mapColorToDepth_ByteBuffer(
            targetCx, targetCy,
            frameData, width, height,          // depth frame (byte[] Z16)
            fx_d, fy_d, cx_d, cy_d,            // intrinsics depth
            fx_c, fy_c, cx_c, cy_c,            // intrinsics color
            R_dc, t_dc                         // extrinsics D->C
        );

        if (res == null) {
            // mapping ไม่เจอ → แจ้งเตือน และ fallback
            int pZmm = getZmmAt(frameData, width, height, fallbackX, fallbackY);
            SmartDashboard.putString("Depth/Error", "mapColorToDepth failed, use fallback");
            SmartDashboard.putNumber("Depth/PointZ_mm", pZmm);
            SmartDashboard.putNumber("Depth/dx", fallbackX);
            SmartDashboard.putNumber("Depth/dy", fallbackY);
            return;
        }

        int dx = res.ux, dy = res.uy;
        double Zmm = res.zMm;

        // คำนวณ pX,pY (ถ้าต้องการ) ด้วย FOV depth (องศาจริงของรุ่นคุณ)
        double fov_w = 79.0, fov_h = 62.0;
        double theta_w = (fov_w / (double) width)  * (dx - (width  / 2.0));
        double theta_h = (fov_h / (double) height) * (dy - (height / 2.0));
        double pX = Zmm * Math.tan(Math.toRadians(theta_w));
        double pY = Zmm * Math.tan(Math.toRadians(theta_h));
        double pZ = Zmm;

        SmartDashboard.putString("Data: ",
            "x: " + Math.round(pX) + "mm, y: " + Math.round(pY) + "mm, z: " + pZ + "mm @(" + dx + "," + dy + ")"
            + "  [from VisionFruit (" + targetCx + "," + targetCy + ")]");
        SmartDashboard.putNumber("Depth/PointZ_mm", Zmm);
        SmartDashboard.putNumber("Depth/PointZ_m", Zmm / 1000.0);
        SmartDashboard.putNumber("Depth/dx", dx);
        SmartDashboard.putNumber("Depth/dy", dy);
    }

    // === [ADD] อ่านค่า Z16 (mm) ที่พิกัด (x,y) จาก byte[] ของ depth frame
    private int getZmmAt(byte[] z16, int w, int h, int x, int y) {
        int pixelIndex = y * w + x;
        int byteIndex  = pixelIndex * 2;
        if (byteIndex + 1 >= z16.length) return 0;
        int lo = z16[byteIndex] & 0xFF;
        int hi = z16[byteIndex + 1] & 0xFF;
        return (hi << 8) | lo; // mm
    }

    // === [ADD] mapping depth->color แบบวนทั้งเฟรม (ถ้าช้า ค่อยลดเป็นกรอบเล็ก ๆ )
    private PixelDepthResult mapColorToDepth_ByteBuffer(
            int targetU, int targetV,
            byte[] depthZ16, int dW, int dH,
            double fx_d, double fy_d, double cx_d, double cy_d,
            double fx_c, double fy_c, double cx_c, double cy_c,
            double[][] R, double[] t
    ) {
        if (depthZ16 == null || depthZ16.length < dW * dH * 2) return null;

        int bestUd = -1, bestVd = -1;
        int bestErr = Integer.MAX_VALUE;
        double bestZ = 0.0;

        for (int vd = 0; vd < dH; vd++) {
            int rowBasePx = vd * dW;
            int rowBaseB  = rowBasePx * 2;
            for (int ud = 0; ud < dW; ud++) {
                int byteIndex = rowBaseB + ud * 2;
                int lo = depthZ16[byteIndex] & 0xFF;
                int hi = depthZ16[byteIndex + 1] & 0xFF;
                int z16 = (hi << 8) | lo;
                if (z16 == 0) continue; // hole/no data

                double Z = (double) z16; // mm

                // back-project depth pixel -> 3D (depth camera)
                double Xd = (ud - cx_d) / fx_d * Z;
                double Yd = (vd - cy_d) / fy_d * Z;
                double Zd = Z;

                // transform D->C : Pc = R*Pd + t
                double Xc = R[0][0]*Xd + R[0][1]*Yd + R[0][2]*Zd + t[0];
                double Yc = R[1][0]*Xd + R[1][1]*Yd + R[1][2]*Zd + t[1];
                double Zc = R[2][0]*Xd + R[2][1]*Yd + R[2][2]*Zd + t[2];
                if (Zc <= 0) continue;

                // project ไปพิกเซลบนภาพสี
                int uc = (int) Math.round(fx_c * (Xc / Zc) + cx_c);
                int vc = (int) Math.round(fy_c * (Yc / Zc) + cy_c);

                // เลือกพิกเซล depth ที่ฉายแล้ว "ใกล้" (cx,cy) ที่สุด
                int manhattan = Math.abs(uc - targetU) + Math.abs(vc - targetV);
                if (manhattan < bestErr) {
                    bestErr = manhattan;
                    bestUd = ud;
                    bestVd = vd;
                    bestZ = Z;
                    if (manhattan == 0) break; // ตรงพอดี
                }
            }
            if (bestErr == 0) break;
        }

        return (bestUd >= 0) ? new PixelDepthResult(bestUd, bestVd, bestZ) : null;
    }

    /**
     * Process the frame set
     * 
     * @param frameSet new frame set
     */
    private void processFrameSet(FrameSet frameSet)
    {
        // Get the color frame in frameSet.
        try (ColorFrame colorFrame = frameSet.getFrame(FrameType.COLOR)) 
        {
            if (null != colorFrame) 
            {
                // print the color frame's information.
                printVideoFrame(colorFrame, SensorType.COLOR);
            }
        } 
        catch(Exception e) 
        {
            e.printStackTrace();
        }
        // Get the depth frame in frameSet.
        try (DepthFrame depthFrame = frameSet.getFrame(FrameType.DEPTH)) 
        {
            if (null != depthFrame) 
            {
                // print the depth frame's information.
                printVideoFrame(depthFrame, SensorType.DEPTH);
                processDepthFrame(depthFrame);
            }
        } 
        catch(Exception e) 
        {
            e.printStackTrace();
        }
        // Get the ir frame in frameSet.
        try (IRFrame irFrame = frameSet.getFrame(FrameType.IR)) 
        {
            if (null != irFrame) 
            {
                // print the ir frame's information.
                printVideoFrame(irFrame, SensorType.IR);
            }
        } 
        catch(Exception e) 
        {
            e.printStackTrace();
        }
    }

    public int getpZmm(){
        return PZMM;
    }
}
