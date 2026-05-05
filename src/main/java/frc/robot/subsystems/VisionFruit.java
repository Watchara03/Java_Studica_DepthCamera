package frc.robot.subsystems;

import org.opencv.core.Mat;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;
import org.opencv.imgproc.Moments;
import org.opencv.highgui.HighGui;

import edu.wpi.cscore.CvSink;
import edu.wpi.cscore.CvSource;
import edu.wpi.cscore.UsbCamera;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class VisionFruit extends SubsystemBase {
    

    private final ShuffleboardTab tab = Shuffleboard.getTab("Vision");

    // sliders
    private NetworkTableEntry hMin, hMax, sMin, sMax, vMin, vMax;
    // read-only display
    private NetworkTableEntry H_Min, H_Max, S_Min, S_Max, V_Min, V_Max;


    private boolean widgetsInited = false;   // กันการสร้างซ้ำ

  // SetDetectedFruit
    //////////////////////////////////////////////////////////////////////////////////////////////////////////
    private final NetworkTableEntry D_OrangesNew = tab.add("Detect OrangesNew", false).withWidget("Toggle Button").withPosition(0, 0).getEntry();
    private final NetworkTableEntry D_Peaches = tab.add("Detect Peaches", false).withWidget("Toggle Button").withPosition(1, 0).getEntry();
    private final NetworkTableEntry D_Apples  = tab.add("Detect Apples", false).withWidget("Toggle Button").withPosition(2, 0).getEntry();
    private final NetworkTableEntry D_Mangosteens = tab.add("Detect Mangosteens", false).withWidget("Toggle Button").withPosition(3, 0).getEntry();
    private final NetworkTableEntry D_Kiwis   = tab.add("Detect Kiwis", false).withWidget("Toggle Button").withPosition(4, 0).getEntry();
    private final NetworkTableEntry D_Limes   = tab.add("Detect Limes", false).withWidget("Toggle Button").withPosition(5, 0).getEntry();

    // private final NetworkTableEntry name_furit   = tab.add("name_furit", "").withPosition(6, 1).getEntry();
    
    // private final NetworkTableEntry D_Custard_Apple = tab.add("Detect Custard_Apple", false).withWidget("Toggle Button").withPosition(6, 0).getEntry();
    private final NetworkTableEntry D_Green_Lemon = tab.add("Detect Green_Lemon", false).withWidget("Toggle Button").withPosition(7, 0).getEntry();
    private final NetworkTableEntry D_Persimmon  = tab.add("Detect D_Persimmon", false).withWidget("Toggle Button").withPosition(8, 0).getEntry();
    private final NetworkTableEntry D_Passion = tab.add("Detect D_Passion", false).withWidget("Toggle Button").withPosition(9, 0).getEntry();
    private final NetworkTableEntry D_Pomegranate   = tab.add("Detect D_Pomegranate", false).withWidget("Toggle Button").withPosition(10, 0).getEntry();
    private final NetworkTableEntry D_Yellow_lemon   = tab.add("Detect D_Yellow_lemon", false).withWidget("Toggle Button").withPosition(11, 0).getEntry();
    private final NetworkTableEntry D_Gartic = tab.add("Detect D_Gartic", false).withWidget("Toggle Button").withPosition(12, 0).getEntry();
    // SetTreeFruit
    private final NetworkTableEntry OrangesTree = tab.add("Oranges Tree", 0).withPosition(0, 1).getEntry();
    private final NetworkTableEntry PeachesTree = tab.add("Peaches Tree", 0).withPosition(1, 1).getEntry();
    private final NetworkTableEntry ApplesTree = tab.add("Apples Tree", 0).withPosition(2, 1).getEntry();
    private final NetworkTableEntry MangosteensTree = tab.add("Mangosteens Tree", 0).withPosition(3, 1).getEntry();
    private final NetworkTableEntry KiwisTree = tab.add("Kiwis Tree", 0).withPosition(4, 1).getEntry();
    private final NetworkTableEntry LimesTree = tab.add("Limes Tree", 0).withPosition(5, 1).getEntry();

    // SetTreeFruit
    private final NetworkTableEntry OrangesDrop = tab.add("OrangesDrop", 0).withPosition(0, 2).getEntry();
    private final NetworkTableEntry PeachesDrop = tab.add("PeachesDrop", 0).withPosition(1, 2).getEntry();
    private final NetworkTableEntry ApplesDrop = tab.add("ApplesDrop", 0).withPosition(2, 2).getEntry();
    private final NetworkTableEntry MangosteensDrop = tab.add("MangosteensDrop", 0).withPosition(3, 2).getEntry();
    private final NetworkTableEntry KiwisDrop = tab.add("KiwisDrop", 0).withPosition(4, 2).getEntry();
    private final NetworkTableEntry LimesDrop = tab.add("LimesDrop", 0).withPosition(5, 2).getEntry();
  
    // SetZoneFruit
    private final NetworkTableEntry N_OrangesZone = tab.add("Oranges Zone", 0).withPosition(0, 3).getEntry();
    private final NetworkTableEntry N_PeachesZone = tab.add("Peaches Zone", 0).withPosition(1, 3).getEntry();
    private final NetworkTableEntry N_ApplesZone = tab.add("Apples Zone", 0).withPosition(2, 3).getEntry();
    private final NetworkTableEntry N_MangosteensZone = tab.add("Mangosteens Zone", 0).withPosition(3, 3).getEntry();
    private final NetworkTableEntry N_KiwisZone = tab.add("Kiwis Zone", 0).withPosition(4, 3).getEntry();
    private final NetworkTableEntry N_LimesZone = tab.add("Limes Zone", 0).withPosition(5, 3).getEntry();
    
    // SetZoneFruit
    private final NetworkTableEntry Tree1_Zone = tab.add("Tree1_Zone", 0).withPosition(0, 4).getEntry();
    private final NetworkTableEntry Tree2_Zone = tab.add("Tree2_Zone", 0).withPosition(1, 4).getEntry();
    private final NetworkTableEntry Tree3_Zone = tab.add("Tree3_Zone", 0).withPosition(2, 4).getEntry();
    private final NetworkTableEntry Tree4_Zone = tab.add("Tree4_Zone", 0).withPosition(3, 4).getEntry();
    private final NetworkTableEntry Tree5_Zone = tab.add("Tree5_Zone", 0).withPosition(4, 4).getEntry();
    private final NetworkTableEntry Tree6_Zone = tab.add("Tree6_Zone", 0).withPosition(5, 4).getEntry();
    private final NetworkTableEntry Tree7_Zone = tab.add("Tree7_Zone", 0).withPosition(6, 4).getEntry();
    private final NetworkTableEntry Tree8_Zone = tab.add("Tree8_Zone", 0).withPosition(7, 4).getEntry();
    
    // SetZoneFruit
    private final NetworkTableEntry Tree1_Drop = tab.add("Tree1_Drop", 0).withPosition(0, 5).getEntry();
    private final NetworkTableEntry Tree2_Drop = tab.add("Tree2_Drop", 0).withPosition(1, 5).getEntry();
    private final NetworkTableEntry Tree3_Drop = tab.add("Tree3_Drop", 0).withPosition(2, 5).getEntry();
    private final NetworkTableEntry Tree4_Drop = tab.add("Tree4_Drop", 0).withPosition(3, 5).getEntry();
    private final NetworkTableEntry Tree5_Drop = tab.add("Tree5_Drop", 0).withPosition(4, 5).getEntry();
    private final NetworkTableEntry Tree6_Drop = tab.add("Tree6_Drop", 0).withPosition(5, 5).getEntry();
    private final NetworkTableEntry Tree7_Drop = tab.add("Tree7_Drop", 0).withPosition(6, 5).getEntry();
    private final NetworkTableEntry Tree8_Drop = tab.add("Tree8_Drop", 0).withPosition(7, 5).getEntry();
    
    



    // ตัวแปรเก็บชื่อสีที่ตรวจพบล่าสุด
    private volatile String detectedColor = "None";
    private volatile String detectedFruit = "None";
    private volatile String Shape = "None";
    private volatile int cx = 0;
    private volatile int cy = 0;

    public static volatile double cx_py = -1;
public static volatile double cy_py = -1;

    private volatile int zone = 0;
    private volatile double Area = 0;

    private Thread visionThread;

    private Boolean show = false; // ใช้สำหรับเปิด ปิดการส่งข้อมูไป Shuffleboard ของ HSV 
    private boolean show_cx_cy = true; // ใช้สำหรับเปิด ปิดการส่งข้อมูไป Shuffleboard ของ show_cx_cy

    private static final int FRAME_W = 640;
    private static final int FRAME_H = 480;
    // private static final int FRAME_H = 480;

    // เส้นแบ่งบน-ล่าง (ค่า Y ในพิกเซล) ปรับให้ตรงกับภาพจริง
    private static final int HORIZON_Y = 290;

    private static final int Setrow_W = 392;
    private static final int Setrow_H = 281;

    // ใช้เส้นแบ่งเดียวกันทั้งคำนวณโซนและวาดกริด
    private int leftColWidth  = 250;  // ปรับได้ ระยะจากขอบซ้ายถึงเส้นตั้งซ้าย
    private int rightColWidth = 250;  // ปรับได้ ระยะจากขอบขวาถึงเส้นตั้งขวา
    private int leftLineX  = leftColWidth; // ระยะจากขอบซ้ายของภาพ → ถึงเส้นตั้งแรก (หน่วยพิกเซล)
    private int rightLineX = FRAME_W - rightColWidth; //ระยะจากขอบขวาของภาพ → ถึงเส้นตั้งขวา

    private double setlow_aspect = 0.18; //ถ้า aspect < 0.90 → กว้างน้อยกว่าสูงมากเกินไป (ผอมสูง) → ไม่ใช่ทรงใกล้จัตุรัส  ของ Mangosteens
    private double setup_aspect = 1.75; //ถ้า aspect > 1.10 → กว้างกว่าสูงมากเกินไป (อ้วนเตี้ย) → ไม่ใช่ทรงใกล้จัตุรัส ของ Mangosteens

    private int countVision = 0;


    // เก็บออบเจ็กต์ไว้ที่ระดับคลาส เพื่อปิดได้ภายหลัง
    private UsbCamera camera;
    private CvSink cvSink;
    private CvSource outputStream;
    private CvSource maskStream;

    // ====เก็บคอนฟิกผลไม้====
    static class Config {
        final String name;
        final Scalar lower, upper;    // HSV
        final double minArea, maxArea;
        final Scalar drawColor;       // BGR

        Config(String name, double[] lo, double[] up, double minA, double maxA, double[] bgr) {
            this.name = name;
            this.lower = new Scalar(lo);
            this.upper = new Scalar(up);
            this.minArea = minA;
            this.maxArea = maxA;
            this.drawColor = new Scalar(bgr);
        }
    }

    static class Det {
        Rect rLocal;            // กล่องในพิกัด ROI (ใช้วาดบน viewAdj)
        String label;
        Scalar color;
        int cxLocal, cyLocal;   // centroid ในพิกัด ROI (ใช้วาดจุด)
        int cxFull,  cyFull;    // centroid ในพิกัดภาพเต็ม (ใช้คำนวณโซน/ส่งค่า)
        int zone;
        double area;
    
        Det(Rect rLocal, String label, Scalar color,
            int cxLocal, int cyLocal, int cxFull, int cyFull,
            int zone, double area) {
            this.rLocal = rLocal; this.label = label; this.color = color;
            this.cxLocal = cxLocal; this.cyLocal = cyLocal;
            this.cxFull  = cxFull;  this.cyFull  = cyFull;
            this.zone = zone; this.area = area;
        }
    } 
 
    // ====ปรับค่า==== String name, double[] lower, double[] upper, double minArea, double maxArea, double[] drawColor
    private static final Config[] FRUITS = new Config[] {

        /**
         * IN Maze 
         */
        // new Config("Oranges",       new double[]{  0,  255,  88}, new double[]{ 10,255, 255}, 1000,  40000, new double[]{0,165,255}),
        // new Config("Peaches",       new double[]{ 0,50, 84}, new double[]{ 34,183,255}, 3000, 40000, new double[]{180,105,255}),
        // new Config("Apples",        new double[]{ 23, 122,64}, new double[]{ 46, 255,255}, 5000,  60000, new double[]{0,255,0}),
        new Config("Mangosteens",   new double[]{ 161,0,0}, new double[]{ 179,255,62}, 1200, 20000, new double[]{128,0,128}),
        // new Config("Kiwis",         new double[]{ 11,199,68}, new double[]{ 22,255,132}, 1500, 40000, new double[]{139,69,19}),
        // new Config("Limes",         new double[]{ 34, 219, 0}, new double[]{ 56,255,47}, 2000, 40000, new double[]{0,100,0}),


        /**
         * Vision 
         */

         //////////////////////////////////////////////////////////////////////////////////////////////////////////
        new Config("OrangesNew",       new double[]{  0,  108,  133}, new double[]{ 25,255, 255}, 1000,  40000, new double[]{0,165,255}),
        new Config("Peaches",       new double[]{ 7,77, 118}, new double[]{ 24,180,214}, 3000, 40000, new double[]{180,105,255}),
        new Config("Apples",        new double[]{ 23, 122,64}, new double[]{ 46, 255,255}, 5000,  60000, new double[]{0,255,0}),
        new Config("Mangosteens",   new double[]{ 96,0,0}, new double[]{ 25,255,43}, 1200, 20000, new double[]{128,0,128}),
        new Config("Kiwis",         new double[]{ 14,169,38}, new double[]{ 29,255,135}, 1500, 40000, new double[]{139,69,19}),
        new Config("Limes",         new double[]{ 34, 219, 0}, new double[]{ 56,255,47}, 1000, 40000, new double[]{0,100,0}),
        // new Config("Custard_Apple",       new double[]{  24,  153,  63}, new double[]{ 41,255, 204}, 1000,  40000, new double[]{0,165,255}),
        new Config("Green_Lemon",       new double[]{ 41,91, 1}, new double[]{ 67,255,113}, 3000, 40000, new double[]{180,105,255}),
        new Config("Persimmon",        new double[]{ 5, 190,105}, new double[]{ 19, 255,232}, 5000,  60000, new double[]{0,255,0}),
        new Config("Passion",   new double[]{ 168,89,32}, new double[]{ 12,232,191}, 1500, 10000, new double[]{128,0,128}),
        new Config("Pomegranate",         new double[]{ 168,89,32}, new double[]{  12,232,191}, 10000, 40000, new double[]{139,69,19}),
        new Config("Yellow_lemon",         new double[]{ 20, 179, 155}, new double[]{ 32,255,255}, 2000, 40000, new double[]{0,100,0}),
        new Config("Gartic",         new double[]{ 12, 0, 137}, new double[]{ 31,72,255}, 20000, 40000, new double[]{0,100,0})

    };
   

    private static Config[] resolveFruitTargets(String fruit) {
        if (fruit == null || fruit.isBlank() || fruit.equalsIgnoreCase("ALL")) {
            return FRUITS; // จับทุกชนิด
        }
        String f = fruit.trim().toLowerCase();
        java.util.List<Config> list = new java.util.ArrayList<>();
        for (Config c : FRUITS) {
            if (c.name.equalsIgnoreCase(f)) list.add(c);
        }
        // ถ้าไม่เจอชื่อ → fallback เป็นทุกชนิด (กันพลาด)
        if (list.isEmpty()) {
            SmartDashboard.putString("Vision/Warning", "Fruit '" + fruit + "' not found. Using ALL.");
            return FRUITS;
        }
        return list.toArray(new Config[0]);
    }
    // รองรับ H wrap-around: ถ้า H_low > H_up แยกเป็น [hL..179] ∪ [0..hU]
    private static Mat makeMaskHSVWithWrap(Mat hsv, Scalar lower, Scalar upper) {
        double hL = lower.val[0], sL = lower.val[1], vL = lower.val[2];
        double hU = upper.val[0], sU = upper.val[1], vU = upper.val[2];

        Mat mask = new Mat();
        if (hL <= hU) {
            Core.inRange(hsv, new Scalar(hL, sL, vL), new Scalar(hU, sU, vU), mask);
        } else {
            Mat m1 = new Mat(), m2 = new Mat();
            Core.inRange(hsv, new Scalar(hL, sL, vL), new Scalar(179, sU, vU), m1);
            Core.inRange(hsv, new Scalar(0,  sL, vL), new Scalar(hU, sU, vU), m2);
            Core.bitwise_or(m1, m2, mask);
            m1.release(); m2.release();
        }
        return mask;
    }

    //สำหรับเรียกใช้คำสั่ง
    public VisionFruit() {
        // CutTestcam_Thread();
        Vision_Thread_FruitFull();
        // Vision_Thread_FruitROI();
        // Vision_Thread_FruitROI("Oranges");
    }


    // ====== เรียกเมธอดนี้เมื่อต้องการแสดง (เช่นใน constructor หรือ robotInit) ======
    public void initShuffleboard(boolean runshow) {
        if (!runshow || widgetsInited) return;
        hMin = tab.add("H Min", 0).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 179)).withPosition(7, 0).getEntry();
        hMax = tab.add("H Max", 179).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 179)).withPosition(9, 0).getEntry();
        sMin = tab.add("S Min", 0).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 255)).withPosition(7, 1).getEntry();
        sMax = tab.add("S Max", 255).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 255)).withPosition(9, 1).getEntry();
        vMin = tab.add("V Min", 0).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 255)).withPosition(7, 2).getEntry();
        vMax = tab.add("V Max", 255).withWidget(BuiltInWidgets.kNumberSlider).withProperties(Map.of("min", 0, "max", 255)).withPosition(9, 2).getEntry();
        
        H_Min = tab.add("H_Min", 0).withWidget(BuiltInWidgets.kTextView).withPosition(11, 0).getEntry();
        H_Max = tab.add("H_Max", 0).withWidget(BuiltInWidgets.kTextView).withPosition(12, 0).getEntry();
        S_Min = tab.add("S_Min", 0).withWidget(BuiltInWidgets.kTextView).withPosition(11, 1).getEntry();
        S_Max = tab.add("S_Max", 0).withWidget(BuiltInWidgets.kTextView).withPosition(12, 1).getEntry();
        V_Min = tab.add("V_Min", 0).withWidget(BuiltInWidgets.kTextView).withPosition(11, 2).getEntry();
        V_Max = tab.add("V_Max", 0).withWidget(BuiltInWidgets.kTextView).withPosition(12, 2).getEntry();

        widgetsInited = true;
    }

    /**
     * คำนวณหมายเลขโซนจากตำแหน่งพิกัด (cx, cy)
     * โดยใช้เส้นแบ่งแนวตั้ง (leftLineX, rightLineX) และเส้นแนวนอน (horizonY)
     *
     * โซนทั้งหมดมี 6:
     *   1 = บนซ้าย,  2 = บนกลาง,  3 = บนขวา
     *   4 = ล่างซ้าย, 5 = ล่างกลาง, 6 = ล่างขวา
     *
     * @param cx         พิกัด X ของจุด (pixel)
     * @param cy         พิกัด Y ของจุด (pixel)
     * @param leftLineX  ตำแหน่งเส้นตั้งซ้าย
     * @param rightLineX ตำแหน่งเส้นตั้งขวา
     * @param horizonY   ตำแหน่งเส้นแนวนอน (แบ่งบน-ล่าง)
     * @return หมายเลขโซน 1–6
     */
    private int zoneFrom(int cx, int cy, int leftLineX, int rightLineX, int horizonY) {
        // -------------------------
        // 1) กำหนดคอลัมน์ (col)
        // -------------------------
        int col;
        if (cx < leftLineX) {
            col = 0; // คอลัมน์ซ้าย
        } 
        else if (cx < rightLineX) {
            col = 1; // คอลัมน์กลาง
        } 
        else {
            col = 2; // คอลัมน์ขวา
        }

        // -------------------------
        // 2) กำหนดแถว (row)
        // -------------------------
        int row;
        if (cy < horizonY) {
            row = 0; // แถวบน
        } 
        else {
            row = 1; // แถวล่าง
        }

        // -------------------------
        // 3) แปลง (row, col) → หมายเลขโซน
        // -------------------------
        // แถวบน → โซน 1, 2, 3
        // แถวล่าง → โซน 4, 5, 6
        if (row == 0) {
            return col + 1;
        } else {
            return col + 4;
        }
    }


    public void Vision_Thread_FruitROI(String fruit) {
        if (visionThread != null && visionThread.isAlive()) visionThread.interrupt();
        
        // เลือกชุดผลไม้จากพารามิเตอร์
        final Config[] TARGETS = resolveFruitTargets(fruit);
        
        visionThread = new Thread(() -> {
            camera = CameraServer.getInstance().startAutomaticCapture();
            camera.setResolution(640, 480);
            camera.setFPS(30);

            cvSink = CameraServer.getInstance().getVideo();
            outputStream = CameraServer.getInstance().putVideo("ColorDetect", FRAME_W, FRAME_H);
            maskStream   = CameraServer.getInstance().putVideo("Mask", FRAME_W, FRAME_H);

            final int SRC_W = FRAME_W, SRC_H = FRAME_H;

            // ROI กลางภาพ (ซูมแบบรูปที่ 2)
            int roiW = Setrow_W, roiH = Setrow_H;
            int roiX = (SRC_W - roiW) / 2;
            int roiY = (SRC_H - roiH) / 2;
            final Rect ROI = new Rect(roiX, roiY, roiW, roiH);

            Mat source = new Mat(), adjusted = new Mat(), hsv = new Mat(), mask = new Mat();
            Mat kernel = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(5,5));

            long lastDash = 0;
            final long DASH_INTERVAL_MS = 100;

            
            while (!Thread.interrupted()) {
                if (cvSink.grabFrame(source) == 0) continue;

                double alpha = 1.0 ;
                double beta  = 0.0 ;
                source.convertTo(adjusted, -1, alpha, beta);

            // === ใช้เฉพาะ ROI ===
            Mat viewAdj = new Mat(adjusted, ROI);
            Imgproc.cvtColor(viewAdj, hsv, Imgproc.COLOR_BGR2HSV);

            Mat maskAllROI = Mat.zeros(hsv.size(), CvType.CV_8UC1);
            boolean pushDash = (System.currentTimeMillis() - lastDash) >= DASH_INTERVAL_MS;

                // เลือกเป้าหมายที่ดีที่สุดต่อเฟรม
                int bestZone = 0;
                double bestArea = 0.0;

                for (Config cfg : TARGETS) {

                    // Core.inRange(hsv, cfg.lower, cfg.upper, mask);
                    // Imgproc.dilate(mask, mask, kernel);
                    // Core.bitwise_or(maskAllROI, mask, maskAllROI);

                    Mat maskTmp = makeMaskHSVWithWrap(hsv, cfg.lower, cfg.upper);
                    Imgproc.morphologyEx(maskTmp, maskTmp, Imgproc.MORPH_OPEN,  kernel);
                    Imgproc.morphologyEx(maskTmp, maskTmp, Imgproc.MORPH_CLOSE, kernel);
                    Core.bitwise_or(maskAllROI, maskTmp, maskAllROI);
                    mask = maskTmp; // ใช้ต่อกับ findContours เหมือนเดิม

                    List<MatOfPoint> contours = new ArrayList<>();
                    Imgproc.findContours(mask, contours, new Mat(),
                            Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

                    for (MatOfPoint c : contours) {
                        double area = Imgproc.contourArea(c);
                        if (area < cfg.minArea || area > cfg.maxArea) continue;

                        MatOfPoint2f curve = new MatOfPoint2f(c.toArray());
                        double peri = Imgproc.arcLength(curve, true);
                        MatOfPoint2f approx = new MatOfPoint2f();
                        Imgproc.approxPolyDP(curve, approx, 0.04 * peri, true);
                        int v = (int) approx.total();
                        // String shape;
                        switch (v) {
                            case 3:  Shape = "Triangle"; break;
                            case 4:  Shape = "Quad";     break;
                            case 5:  Shape = "Pentagon"; break;
                            default: Shape = "Circle";   break;
                        }

                        Moments m = Imgproc.moments(c);
                        if (m.get_m00() <= 0) { curve.release(); approx.release(); continue; }
                        int cxLocal = (int)(m.get_m10()/m.get_m00());
                        int cyLocal = (int)(m.get_m01()/m.get_m00());

                        // พิกัดเต็มภาพ
                        cx = cxLocal + ROI.x;
                        cy = cyLocal + ROI.y;

                        // โซน 1..6
                        zone = zoneFrom(cx, cy, leftLineX, rightLineX, HORIZON_Y);
                        if (area > bestArea) { bestArea = area; bestZone = zone; }

                        Rect rLocal = Imgproc.boundingRect(c);

                        //////////////////////////////////////////////////////////////////////
                        // ==== เพิ่มเงื่อนไข Mangosteens ที่นี่ ====
                        if ("Mangosteens".equals(cfg.name)) {
                            double aspect = (double) rLocal.width / rLocal.height;  // ใกล้ 1 คือเกือบจัตุรัส
                            /**
                             * ถ้า aspect < 0.90 → กว้างน้อยกว่าสูงมากเกินไป (ผอมสูง) → ไม่ใช่ทรงใกล้จัตุรัส
                             * ถ้า aspect > 1.10 → กว้างกว่าสูงมากเกินไป (อ้วนเตี้ย) → ไม่ใช่ทรงใกล้จัตุรัส
                             */
                            if (aspect < setlow_aspect || aspect > setup_aspect) {
                                // ไม่ผ่านเงื่อนไขรูปทรง -> ข้ามคอนทัวร์นี้
                                curve.release();
                                approx.release();
                                continue;
                            }
                        }
                        // วาดบนภาพซูม (พิกัด ROI)
                        Imgproc.rectangle(viewAdj, rLocal.tl(), rLocal.br(), cfg.drawColor, 2);
                        Imgproc.circle(viewAdj, new Point(cxLocal, cyLocal), 5, cfg.drawColor, -1);
                        Imgproc.putText(viewAdj,
                            String.format("%s %s (%.0f) Z%d", cfg.name, Shape, area, zone),
                            new Point(rLocal.x, Math.max(0, rLocal.y - 5)),
                            0, 0.6, cfg.drawColor, 2);

                        detectedFruit = cfg.name;
                        Area = area;

                        if (pushDash && show_cx_cy) {
                            SmartDashboard.putNumber(cfg.name + " cx", cx);
                            SmartDashboard.putNumber(cfg.name + " cy", cy);
                            SmartDashboard.putString(cfg.name + " shape", Shape);
                            SmartDashboard.putNumber(cfg.name + " area", area);
                            SmartDashboard.putNumber(cfg.name + " zone", zone);
                            lastDash = System.currentTimeMillis();
                        }
                        curve.release(); approx.release();
                    }
                }



                // ขยาย ROI กลับเป็น 640x480 (ซูม)
                Mat display = new Mat();
                Imgproc.resize(viewAdj, display, new Size(SRC_W, SRC_H));
                Mat displayMask = new Mat();
                Imgproc.resize(maskAllROI, displayMask, new Size(SRC_W, SRC_H));


                // วาดเส้นตั้ง
                Imgproc.line(display, new Point(leftLineX, 0), new Point(leftLineX, FRAME_H), new Scalar(255,255,255), 2);
                Imgproc.line(display, new Point(rightLineX, 0), new Point(rightLineX, FRAME_H), new Scalar(255,255,255), 2);
                // เส้นแนวนอน (ยังคงอยู่ตรงกลาง หรือใช้ HORIZON_Y)
                Imgproc.line(display, new Point(0, HORIZON_Y), new Point(FRAME_W, HORIZON_Y), new Scalar(255,255,255), 2);
                
                outputStream.putFrame(display);
                maskStream.putFrame(displayMask);

                display.release();
                displayMask.release();
                maskAllROI.release();
                viewAdj.release();

                try { 
                    Thread.sleep(50); }
                catch (InterruptedException e) { 
                    Thread.currentThread().interrupt(); break; }
            }

            source.release();
            adjusted.release();
            hsv.release();
            mask.release();
        }, "VisionThread");

        visionThread.setDaemon(true);
        visionThread.setPriority(Thread.NORM_PRIORITY - 1);
        visionThread.start();
    }
    
    public void Vision_Thread_FruitROI() {
        if (visionThread != null && visionThread.isAlive()) visionThread.interrupt();

        visionThread = new Thread(() -> {
            camera = CameraServer.getInstance().startAutomaticCapture();
            // camera.setResolution(640, 480);
            camera.setResolution(640, 360);
            camera.setFPS(30);

            cvSink = CameraServer.getInstance().getVideo();
            outputStream = CameraServer.getInstance().putVideo("ColorDetect", FRAME_W, FRAME_H);
            maskStream   = CameraServer.getInstance().putVideo("Mask", FRAME_W, FRAME_H);

            final int SRC_W = FRAME_W, SRC_H = FRAME_H;

            // ROI กลางภาพ (ซูมแบบรูปที่ 2)
            int roiW = Setrow_W, roiH = Setrow_H;
            int roiX = (SRC_W - roiW) / 2;
            int roiY = (SRC_H - roiH) / 2;
            final Rect ROI = new Rect(roiX, roiY, roiW, roiH);

            Mat source = new Mat(), adjusted = new Mat(), hsv = new Mat(), mask = new Mat();
            Mat kernel = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(5,5));

            long lastDash = 0;
            final long DASH_INTERVAL_MS = 100;

            
            while (!Thread.interrupted()) {
                if (cvSink.grabFrame(source) == 0) continue;

                double alpha = 1.0 ;
                double beta  = 0.0 ;
                source.convertTo(adjusted, -1, alpha, beta);

            // === ใช้เฉพาะ ROI ===
            Mat viewAdj = new Mat(adjusted, ROI);
            Imgproc.cvtColor(viewAdj, hsv, Imgproc.COLOR_BGR2HSV);

            Mat maskAllROI = Mat.zeros(hsv.size(), CvType.CV_8UC1);
            boolean pushDash = (System.currentTimeMillis() - lastDash) >= DASH_INTERVAL_MS;

                // เลือกเป้าหมายที่ดีที่สุดต่อเฟรม
                int bestZone = 0;
                double bestArea = 0.0;

                for (Config cfg : FRUITS) {


                    // ข้ามถ้าผลไม้นี้ไม่ได้เปิดตรวจจับ

                    //////////////////////////////////////////////////////////////////////////////////////////////////////////
                    if (cfg.name.equals("OrangesNew")     && !detectOrangesNew()) continue;
                    if (cfg.name.equals("Peaches")     && !detectPeaches()) continue;
                    if (cfg.name.equals("Apples")      && !detectApples()) continue;
                    if (cfg.name.equals("Mangosteens") && !detectMangosteens()) continue;
                    if (cfg.name.equals("Kiwis")       && !detectKiwis()) continue;
                    if (cfg.name.equals("Limes")       && !detectLimes()) continue;
                    // if (cfg.name.equals("Custard_Apple")     && !detectCustard_Apple()) continue;
                    if (cfg.name.equals("Green_Lemon")     && !detectGreen_Lemon()) continue;
                    if (cfg.name.equals("Persimmon")      && !detectPersimmon()) continue;
                    if (cfg.name.equals("Passion") && !detectPassion()) continue;
                    if (cfg.name.equals("Pomegranate")       && !detectPomegranate()) continue;
                    if (cfg.name.equals("Yellow_lemon")       && !detectYellow_lemon()) continue;
                    if (cfg.name.equals("Gartic")       && !detectGartic()) continue;

                    // Core.inRange(hsv, cfg.lower, cfg.upper, mask);
                    // Imgproc.dilate(mask, mask, kernel);
                    // Core.bitwise_or(maskAllROI, mask, maskAllROI);

                    Mat maskTmp = makeMaskHSVWithWrap(hsv, cfg.lower, cfg.upper);
                    Imgproc.morphologyEx(maskTmp, maskTmp, Imgproc.MORPH_OPEN,  kernel);
                    Imgproc.morphologyEx(maskTmp, maskTmp, Imgproc.MORPH_CLOSE, kernel);
                    Core.bitwise_or(maskAllROI, maskTmp, maskAllROI);
                    mask = maskTmp; // ใช้ต่อกับ findContours เหมือนเดิม
                    

                    List<MatOfPoint> contours = new ArrayList<>();
                    Imgproc.findContours(mask, contours, new Mat(),
                            Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

                    for (MatOfPoint c : contours) {
                        double area = Imgproc.contourArea(c);
                        if (area < cfg.minArea || area > cfg.maxArea) continue;

                        MatOfPoint2f curve = new MatOfPoint2f(c.toArray());
                        double peri = Imgproc.arcLength(curve, true);
                        MatOfPoint2f approx = new MatOfPoint2f();
                        Imgproc.approxPolyDP(curve, approx, 0.04 * peri, true);
                        int v = (int) approx.total();
                        // String shape;
                        switch (v) {
                            case 3:  Shape = "Triangle"; break;
                            case 4:  Shape = "Quad";     break;
                            case 5:  Shape = "Pentagon"; break;
                            default: Shape = "Circle";   break;
                        }

                        Moments m = Imgproc.moments(c);
                        if (m.get_m00() <= 0) { curve.release(); approx.release(); continue; }
                        int cxLocal = (int)(m.get_m10()/m.get_m00());
                        int cyLocal = (int)(m.get_m01()/m.get_m00());

                        // พิกัดเต็มภาพ
                        cx = cxLocal + ROI.x;
                        cy = cyLocal + ROI.y;

                        // โซน 1..6
                        zone = zoneFrom(cx, cy, leftLineX, rightLineX, HORIZON_Y);
                        if (area > bestArea) { bestArea = area; bestZone = zone; }

                        // ==== ตรงนี้คำนวณกรอบก่อน ====
                        Rect rLocal = Imgproc.boundingRect(c);

                        // ==== เพิ่มเงื่อนไข Mangosteens ที่นี่ ====
                        if ("Mangosteens".equals(cfg.name)) {

                            double aspect = (double) rLocal.width / rLocal.height;  // ใกล้ 1 คือเกือบจัตุรัส
                            /**
                             * ถ้า aspect < 0.90 → กว้างน้อยกว่าสูงมากเกินไป (ผอมสูง) → ไม่ใช่ทรงใกล้จัตุรัส
                             * ถ้า aspect > 1.10 → กว้างกว่าสูงมากเกินไป (อ้วนเตี้ย) → ไม่ใช่ทรงใกล้จัตุรัส
                             */
                            if (aspect < setlow_aspect || aspect > setup_aspect) {
                                // ไม่ผ่านเงื่อนไขรูปทรง -> ข้ามคอนทัวร์นี้
                                curve.release();
                                approx.release();
                                continue;
                            }
                        }

                        // วาดบนภาพซูม (พิกัด ROI)
                        Imgproc.rectangle(viewAdj, rLocal.tl(), rLocal.br(), cfg.drawColor, 2);
                        Imgproc.circle(viewAdj, new Point(cxLocal, cyLocal), 5, cfg.drawColor, -1);
                        Imgproc.putText(viewAdj,
                            String.format("%s %s (%.0f) Z%d", cfg.name, Shape, area, zone),
                            new Point(rLocal.x, Math.max(0, rLocal.y - 5)),
                            0, 0.6, cfg.drawColor, 2);

                        detectedFruit = cfg.name;
                        Area = area;

                        if (pushDash && show_cx_cy) {
                            SmartDashboard.putNumber(cfg.name + " cx", cx);
                            SmartDashboard.putNumber(cfg.name + " cy", cy);
                            SmartDashboard.putString(cfg.name + " shape", Shape);
                            SmartDashboard.putNumber(cfg.name + " area", area);
                            SmartDashboard.putNumber(cfg.name + " zone", zone);
                            lastDash = System.currentTimeMillis();
                        }
                        curve.release(); 
                        approx.release();
                    }
                }



                // ขยาย ROI กลับเป็น 640x480 (ซูม)
                Mat display = new Mat();
                Imgproc.resize(viewAdj, display, new Size(SRC_W, SRC_H));
                Mat displayMask = new Mat();
                Imgproc.resize(maskAllROI, displayMask, new Size(SRC_W, SRC_H));


                // วาดเส้นตั้ง
                Imgproc.line(display, new Point(leftLineX, 0), new Point(leftLineX, FRAME_H), new Scalar(255,255,255), 2);
                Imgproc.line(display, new Point(rightLineX, 0), new Point(rightLineX, FRAME_H), new Scalar(255,255,255), 2);
                // เส้นแนวนอน (ยังคงอยู่ตรงกลาง หรือใช้ HORIZON_Y)
                Imgproc.line(display, new Point(0, HORIZON_Y), new Point(FRAME_W, HORIZON_Y), new Scalar(255,255,255), 2);
                
                outputStream.putFrame(display);
                maskStream.putFrame(displayMask);

                display.release();
                displayMask.release();
                maskAllROI.release();
                viewAdj.release();

                try { 
                    Thread.sleep(50); }
                catch (InterruptedException e) { 
                    Thread.currentThread().interrupt(); break; }
            }

            source.release();
            adjusted.release();
            hsv.release();
            mask.release();
        }, "VisionThread");

        visionThread.setDaemon(true);
        visionThread.setPriority(Thread.NORM_PRIORITY - 1);
        visionThread.start();
    }
        

    public void Vision_Thread_FruitFull() {
        if (visionThread != null && visionThread.isAlive()) visionThread.interrupt();
    
        visionThread = new Thread(() -> {
            camera = CameraServer.getInstance().startAutomaticCapture();
            camera.setResolution(640, 480);
            camera.setFPS(30);
    
            cvSink = CameraServer.getInstance().getVideo();
            outputStream = CameraServer.getInstance().putVideo("ColorDetect", FRAME_W, FRAME_H);
            maskStream   = CameraServer.getInstance().putVideo("Mask", FRAME_W, FRAME_H);
    
            // === ไม่มี ROI แล้ว ใช้ภาพเต็ม ===
            Mat source = new Mat(), adjusted = new Mat(), hsv = new Mat(), mask = new Mat();
            Mat kernel = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(5,5));
    
            long lastDash = 0;
            final long DASH_INTERVAL_MS = 100;
    
            while (!Thread.interrupted()) {
                if (cvSink.grabFrame(source) == 0) continue;
    
                // ปรับความสว่าง/คอนทราสต์ (ถ้าไม่ต้องการ ปรับ alpha/beta ได้)
                double alpha = 1.0, beta = 0.0;
                source.convertTo(adjusted, -1, alpha, beta);
    
                // === ใช้ "ทั้งภาพ" ตรง ๆ ===
                Mat viewAdj = adjusted;
                Imgproc.cvtColor(viewAdj, hsv, Imgproc.COLOR_BGR2HSV);
    
                Mat maskAllROI = Mat.zeros(hsv.size(), CvType.CV_8UC1);
                boolean pushDash = (System.currentTimeMillis() - lastDash) >= DASH_INTERVAL_MS;
    
                int bestZone = 0;
                double bestArea = 0.0;
    
                for (Config cfg : FRUITS) {
    
 // // ข้ามถ้าผลไม้นี้ไม่ได้เปิดตรวจจับ
                    // if (cfg.name.equals("Oranges")     && !detectOranges()) continue;
                    // if (cfg.name.equals("Peaches")     && !detectPeaches()) continue;
                    // if (cfg.name.equals("Apples")      && !detectApples()) continue;
                    // if (cfg.name.equals("Mangosteens") && !detectMangosteens()) continue;
                    // if (cfg.name.equals("Kiwis")       && !detectKiwis()) continue;
                    // if (cfg.name.equals("Limes")       && !detectLimes()) continue;3

                    // ข้ามถ้าผลไม้นี้ไม่ได้เปิดตรวจจับ
                    //////////////////////////////////////////////////////////////////////////////////////////////////////////
                    if (cfg.name.equals("OrangesNew")     && !detectOrangesNew()) continue;
                    if (cfg.name.equals("Peaches")     && !detectPeaches()) continue;
                    if (cfg.name.equals("Apples")      && !detectApples()) continue;
                    if (cfg.name.equals("Mangosteens") && !detectMangosteens()) continue;
                    if (cfg.name.equals("Kiwis")       && !detectKiwis()) continue;
                    if (cfg.name.equals("Limes")       && !detectLimes()) continue;
                    // if (cfg.name.equals("Custard_Apple")     && !detectCustard_Apple()) continue;
                    if (cfg.name.equals("Green_Lemon")     && !detectGreen_Lemon()) continue;
                    if (cfg.name.equals("Persimmon")      && !detectPersimmon()) continue;
                    if (cfg.name.equals("Passion") && !detectPassion()) continue;
                    if (cfg.name.equals("Pomegranate")       && !detectPomegranate()) continue;
                    if (cfg.name.equals("Yellow_lemon")       && !detectYellow_lemon()) continue;
                    if (cfg.name.equals("Gartic")       && !detectGartic()) continue;
    
    
                    // Core.inRange(hsv, cfg.lower, cfg.upper, mask);
                    // Imgproc.dilate(mask, mask, kernel);
                    // Core.bitwise_or(maskAllROI, mask, maskAllROI);
    
                    Mat maskTmp = makeMaskHSVWithWrap(hsv, cfg.lower, cfg.upper);
                    Imgproc.morphologyEx(maskTmp, maskTmp, Imgproc.MORPH_OPEN,  kernel);
                    Imgproc.morphologyEx(maskTmp, maskTmp, Imgproc.MORPH_CLOSE, kernel);
                    Core.bitwise_or(maskAllROI, maskTmp, maskAllROI);
                    mask = maskTmp; // ใช้ต่อกับ findContours เหมือนเดิม

                    List<MatOfPoint> contours = new ArrayList<>();
                    Imgproc.findContours(mask, contours, new Mat(), Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
    
                    for (MatOfPoint c : contours) {
                        double area = Imgproc.contourArea(c);
                        if (area < cfg.minArea || area > cfg.maxArea) continue;
    
                        MatOfPoint2f curve = new MatOfPoint2f(c.toArray());
                        double peri = Imgproc.arcLength(curve, true);
                        MatOfPoint2f approx = new MatOfPoint2f();
                        Imgproc.approxPolyDP(curve, approx, 0.04 * peri, true);
                        int v = (int) approx.total();
                        switch (v) {
                            case 3:  Shape = "Triangle"; break;
                            case 4:  Shape = "Quad";     break;
                            case 5:  Shape = "Pentagon"; break;
                            default: Shape = "Circle";   break;
                        }
    
                        Moments m = Imgproc.moments(c);
                        if (m.get_m00() <= 0) { curve.release(); approx.release(); continue; }
                        int cxLocal = (int)(m.get_m10()/m.get_m00());
                        int cyLocal = (int)(m.get_m01()/m.get_m00());
    
                        // พิกัด "ทั้งภาพ" เลย (ไม่มี ROI offset แล้ว)
                        cx = cxLocal;
                        cy = cyLocal;
    
                        // โซน 1..6 (พึ่งพาค่าเส้นที่คุณกำหนด)
                        zone = zoneFrom(cx, cy, leftLineX, rightLineX, HORIZON_Y);
                        if (area > bestArea) { bestArea = area; bestZone = zone; }
    
                        // กรอบล้อมคอนทัวร์
                        Rect rLocal = Imgproc.boundingRect(c);
    
                        // เงื่อนไข Mangosteens: aspect ใกล้ 1
                        if ("Mangosteens".equals(cfg.name)) {
                            if (rLocal.height <= 0) { curve.release(); approx.release(); continue; }
                            double aspect = (double) rLocal.width / rLocal.height;
                            // setlow_aspect / setup_aspect ควรเป็นตัวแปร double ตั้งไว้ที่อื่น (เช่น 0.90 / 1.10)
                            if (aspect < setlow_aspect || aspect > setup_aspect) {
                                curve.release();
                                approx.release();
                                continue;
                            }
                        }
    
                        // วาดบนภาพเต็ม
                        Imgproc.rectangle(viewAdj, rLocal.tl(), rLocal.br(), cfg.drawColor, 2);
                        Imgproc.circle(viewAdj, new Point(cxLocal, cyLocal), 5, cfg.drawColor, -1);
                        Imgproc.putText(viewAdj,
                                String.format("%s %s (%.0f) Z%d", cfg.name, Shape, area, zone),
                                new Point(rLocal.x, Math.max(0, rLocal.y - 5)),
                                0, 0.6, cfg.drawColor, 2);
    
                        detectedFruit = cfg.name;
                        Area = area;
    
                        if (pushDash && show_cx_cy) {
                            SmartDashboard.putNumber(cfg.name + " cx", cx);
                            SmartDashboard.putNumber(cfg.name + " cy", cy);
                            // SmartDashboard.putNumber("cx", cx);
                            // SmartDashboard.putNumber("cy", cy);
                            SmartDashboard.putNumber("Depth/Px", cx);
                            SmartDashboard.putNumber("Depth/Py", cy);
                            // VisionFruit.cx_py = cx;
                            // VisionFruit.cy_py = cy;
                            SmartDashboard.putString(cfg.name + " shape", Shape);
                            SmartDashboard.putNumber(cfg.name + " area", area);
                            SmartDashboard.putNumber(cfg.name + " zone", zone);
                            lastDash = System.currentTimeMillis();
                        }
                        curve.release();
                        approx.release();
                    }
                }
    
                // วาดเส้นอ้างอิงบน "ภาพเต็ม"
                Imgproc.line(viewAdj, new Point(leftLineX, 0), new Point(leftLineX, FRAME_H), new Scalar(255,255,255), 2);
                Imgproc.line(viewAdj, new Point(rightLineX, 0), new Point(rightLineX, FRAME_H), new Scalar(255,255,255), 2);
                Imgproc.line(viewAdj, new Point(0, HORIZON_Y), new Point(FRAME_W, HORIZON_Y), new Scalar(255,255,255), 2);
    
                // ส่งภาพออก (ไม่ต้อง resize เพราะเป็น 640x480 อยู่แล้ว)
                outputStream.putFrame(viewAdj);
                maskStream.putFrame(maskAllROI);
    
                maskAllROI.release();
                // **อย่า release viewAdj ตรงนี้** เพราะมันชี้ไปที่ adjusted
                try { Thread.sleep(50); }
                catch (InterruptedException e) { Thread.currentThread().interrupt(); break; }
            }
    
            source.release();
            adjusted.release();
            hsv.release();
            mask.release();
        }, "VisionThread");
    
        visionThread.setDaemon(true);
        visionThread.setPriority(Thread.NORM_PRIORITY - 1);
        visionThread.start();
    }
    


    public void CutTestcam_Thread() {
        show = true ;
        initShuffleboard(true); 
        new Thread(() -> {
            camera = CameraServer.getInstance().startAutomaticCapture();
            camera.setResolution(640, 480);
            camera.setFPS(30);
    
            cvSink = CameraServer.getInstance().getVideo();
            outputStream = CameraServer.getInstance().putVideo("ColorDetect", 640, 480);
            maskStream = CameraServer.getInstance().putVideo("Mask", 640, 480);
    
            Mat source = new Mat();
            Mat adjusted = new Mat();
            Mat hsv = new Mat();
            Mat mask = new Mat();
    
            // ค่าตั้งต้น brightness/contrast
            SmartDashboard.putNumber("Brightness", 1.0);
            SmartDashboard.putNumber("Contrast", 0.0);
    
            while (!Thread.interrupted()) {
                if (cvSink.grabFrame(source) == 0) continue;
    
                // ปรับแสงและความคมชัด
                double alpha = SmartDashboard.getNumber("Brightness", 1.0);
                double beta = SmartDashboard.getNumber("Contrast", 0.0);
    
                source.convertTo(adjusted, -1, alpha, beta);
                Imgproc.cvtColor(adjusted, hsv, Imgproc.COLOR_BGR2HSV);
    
                // อ่านค่าจาก HSV Slider
                Scalar lower = new Scalar(hMin.getDouble(0), sMin.getDouble(0), vMin.getDouble(0));
                Scalar upper = new Scalar(hMax.getDouble(179), sMax.getDouble(255), vMax.getDouble(255));
    
                Core.inRange(hsv, lower, upper, mask);
    
                // ใส่ข้อความบนภาพต้นฉบับ
                Imgproc.putText(adjusted, "Mask Active", new Point(20, 40),
                        0, 1.0, new Scalar(0, 255, 255), 2);
    
                // แสดงผลภาพ
                outputStream.putFrame(adjusted);
                maskStream.putFrame(mask);
    
                try {
                    Thread.sleep(30); // ช่วยลดโหลด CPU
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
        }).start();
    }
    


    public synchronized void Vision_Thread_Color() {
        // หยุด thread เก่าถ้ามี
        if (visionThread != null && visionThread.isAlive()) {
            visionThread.interrupt();
        }
    
        visionThread = new Thread(() -> {
            camera = CameraServer.getInstance().startAutomaticCapture();
            camera.setResolution(640, 480);
            camera.setFPS(30);

            cvSink = CameraServer.getInstance().getVideo();
            outputStream = CameraServer.getInstance().putVideo("ColorDetect", 640, 480);
    
            // เตรียม Mats ใช้ซ้ำ
            Mat source    = new Mat();
            Mat adjusted  = new Mat();
            Mat hsv       = new Mat();
            Mat mask      = new Mat();
    
            // ช่วง HSV ของทั้ง 7 สี
            String[] colorNames = {
                "Red", "Orange", "Yellow", "Green", "Cyan", "Blue", "Magenta"
            };
            Scalar[] lower = {
                new Scalar(0, 120, 70),    // Red
                new Scalar(11, 100, 100),  // Orange
                new Scalar(25, 100, 100),  // Yellow
                new Scalar(35, 100, 100),  // Green
                new Scalar(85, 100, 100),  // Cyan
                new Scalar(100, 150, 0),   // Blue
                new Scalar(140, 100, 100)  // Magenta
            };
            Scalar[] upper = {
                new Scalar(10, 255, 255),
                new Scalar(25, 255, 255),
                new Scalar(34, 255, 255),
                new Scalar(85, 255, 255),
                new Scalar(100, 255, 255),
                new Scalar(130, 255, 255),
                new Scalar(160, 255, 255)
            };
            // สีวาดกรอบ/จุดบนภาพ (B,G,R)
            Scalar[] drawColor = {
                new Scalar(0,0,255),    // Red
                new Scalar(0,165,255),  // Orange
                new Scalar(0,255,255),  // Yellow
                new Scalar(0,255,0),    // Green
                new Scalar(255,255,0),  // Cyan
                new Scalar(255,0,0),    // Blue
                new Scalar(255,0,255)   // Magenta
            };
    
            // sliders
            SmartDashboard.putNumber("Brightness", 1.0);
            SmartDashboard.putNumber("Contrast",   0.0);

            while (!Thread.interrupted()) {
                if (cvSink.grabFrame(source) == 0) continue;
                // ปรับแสง/คอนทราสต์
                double alpha = SmartDashboard.getNumber("Brightness", 1.0);
                double beta = SmartDashboard.getNumber("Contrast",   0.0);
                source.convertTo(adjusted, -1, alpha, beta);

                // BGR → HSV
                Imgproc.cvtColor(adjusted, hsv, Imgproc.COLOR_BGR2HSV);
    
                // วนตรวจแต่ละสี
                for (int i = 0; i < colorNames.length; i++) {
                    // สร้าง mask ของสีที่ i
                    Core.inRange(hsv, lower[i], upper[i], mask);
    
                    // หาคอนทัวร์
                    List<MatOfPoint> contours = new ArrayList<>();
                    Imgproc.findContours(mask, contours, new Mat(),
                                         Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
    
                    for (MatOfPoint c : contours) {
                        if (Imgproc.contourArea(c) < 500) continue;
    
                        Moments m = Imgproc.moments(c);
                        if (m.get_m00() <= 0) continue;
                        int cx = (int)(m.get_m10()/m.get_m00());
                        int cy = (int)(m.get_m01()/m.get_m00());
    
                        // วาดกรอบและจุด
                        Rect r = Imgproc.boundingRect(c);
                        Imgproc.rectangle(adjusted, r.tl(), r.br(), drawColor[i], 2);
                        Imgproc.circle(adjusted, new Point(cx,cy), 5, drawColor[i], -1);
    
                        // ส่งตำแหน่งไป Dashboard
                        SmartDashboard.putNumber(colorNames[i] + " cx", cx);
                        SmartDashboard.putNumber(colorNames[i] + " cy", cy);
                    }
    
                    mask.release();
                }
    
                // แสดงข้อความผลรวม
                Imgproc.putText(adjusted, "Multi-Color Detection", new Point(20, 40),
                                0, 1.0, new Scalar(0,255,255), 2);
                // Imgproc.sh
                // ส่งภาพกลับ Shuffleboard
                outputStream.putFrame(adjusted);
    
                try {
                    Thread.sleep(30);  // ลดโหลด CPU
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
            // ปล่อย resource เมื่อจบ
            source.release();
            adjusted.release();
            hsv.release();
        });
        visionThread.start();
    }
    
    public void Vision_Thread_Color_Area_Shape() {
        // หยุด thread เก่าถ้ามี
        if (visionThread != null && visionThread.isAlive()) {
            visionThread.interrupt();
        }
    
        visionThread = new Thread(() -> {
            camera = CameraServer.getInstance().startAutomaticCapture();
            camera.setResolution(640, 480);
            camera.setFPS(30);
    
            cvSink = CameraServer.getInstance().getVideo();
            outputStream = CameraServer.getInstance().putVideo("ColorDetect", 640, 480);
    
            // เตรียม Mats ใช้ซ้ำ
            Mat source   = new Mat();
            Mat adjusted = new Mat();
            Mat hsv      = new Mat();
            Mat mask     = new Mat();
    
            // ช่วง HSV ของทั้ง 7 สี
            String[] colorNames = { "Red", "Orange", "Yellow", "Green", "Cyan", "Blue", "Magenta" };
            Scalar[] lower = {
                new Scalar(0, 120,  70), new Scalar(11,100,100), new Scalar(25,100,100),
                new Scalar(35,100,100), new Scalar(85,100,100), new Scalar(100,150,0),
                new Scalar(140,100,100)
            };
            Scalar[] upper = {
                new Scalar(10,255,255), new Scalar(25,255,255), new Scalar(34,255,255),
                new Scalar(85,255,255), new Scalar(100,255,255), new Scalar(130,255,255),
                new Scalar(160,255,255)
            };
            // สีวาดกรอบ/จุดบนภาพ (B,G,R)
            Scalar[] drawColor = {
                new Scalar(0,0,255), new Scalar(0,165,255), new Scalar(0,255,255),
                new Scalar(0,255,0), new Scalar(255,255,0), new Scalar(255,0,0),
                new Scalar(255,0,255)
            };
    
            SmartDashboard.putNumber("Brightness", 1.0);
            SmartDashboard.putNumber("Contrast",   0.0);
    
            while (!Thread.interrupted()) {
                if (cvSink.grabFrame(source) == 0) continue;
    
                // ปรับแสง/คอนทราสต์
                double alpha = SmartDashboard.getNumber("Brightness", 1.0);
                double beta  = SmartDashboard.getNumber("Contrast",   0.0);
                source.convertTo(adjusted, -1, alpha, beta);
    
                // BGR → HSV
                Imgproc.cvtColor(adjusted, hsv, Imgproc.COLOR_BGR2HSV);
    
                // วนตรวจแต่ละสี
                for (int i = 0; i < colorNames.length; i++) {
                    // สร้าง mask ของสีที่ i
                    Core.inRange(hsv, lower[i], upper[i], mask);
    
                    // หาคอนทัวร์
                    List<MatOfPoint> contours = new ArrayList<>();
                    Imgproc.findContours(mask, contours, new Mat(),
                                         Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
    
                    for (MatOfPoint c : contours) {
                        double area = Imgproc.contourArea(c);
                        if (area < 500) continue;
    
                        // หามุมและจำแนกรูปทรง
                        MatOfPoint2f curve = new MatOfPoint2f(c.toArray());
                        double peri = Imgproc.arcLength(curve, true);
                        MatOfPoint2f approx = new MatOfPoint2f();
                        Imgproc.approxPolyDP(curve, approx, 0.04 * peri, true);
                        int v = (int) approx.total();
                        switch (v) {
                            case 3:  Shape = "Triangle"; break;
                            case 4:  Shape = "Quad";     break;
                            case 5:  Shape = "Pentagon"; break;
                            default: Shape = "Circle";   break;
                        }
    
                        // หาค่า centroid
                        Moments m = Imgproc.moments(c);
                        int cx = (int)(m.get_m10()/m.get_m00());
                        int cy = (int)(m.get_m01()/m.get_m00()) ;
    
                        Area = area;
                        // วาดกรอบและจุด
                        Rect r = Imgproc.boundingRect(c);
                        Imgproc.rectangle(adjusted, r.tl(), r.br(), drawColor[i], 2);
                        Imgproc.circle(adjusted, new Point(cx, cy), 5, drawColor[i], -1);
    
                        // แสดงชื่อสี, รูปทรง และพื้นที่ในภาพ
                        String label = String.format("%s %s %.0f", colorNames[i], Shape, area);
                        Imgproc.putText(adjusted, label, new Point(r.x, r.y - 5),
                                        0, 0.5, drawColor[i], 1);
    
                        // ส่งตำแหน่ง ขนาดพื้นที่ และรูปทรงไป Dashboard
                        SmartDashboard.putNumber(colorNames[i] + " cx", cx);
                        SmartDashboard.putNumber(colorNames[i] + " cy", cy);
                        SmartDashboard.putString(colorNames[i] + " shape", Shape);
                        SmartDashboard.putNumber(colorNames[i] + " area", area);
                    }
    
                    mask.release();
                }
    
                // ข้อความสรุป
                Imgproc.putText(adjusted, "Multi-Color+Shape+Area", new Point(20, 40),
                                0, 1.0, new Scalar(0,255,255), 2);
    
                // ส่งภาพกลับ Shuffleboard
                outputStream.putFrame(adjusted);
    
                try {
                    Thread.sleep(30);  // ลดโหลด CPU
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
    
            // ปล่อย resource เมื่อจบ
            source.release();
            adjusted.release();
            hsv.release();
            mask.release();
        }); // ปิด new Thread(...)
        
        visionThread.start();
    }
    


    // Getter สำหรับอ่านชื่อสีจากภายนอก Shape
    public String getDetectedFruit() {
        return detectedFruit;
    }
    public String getDetectedColor() {
        return detectedColor;
    }
    public String getShape() {
        return Shape;
    }
    public int getZone()
    {
        return zone;
    }
    public int getCx() {
        return cx;
    }
    public int getCy() {
        return cy;
    }
    public double getArea() {
        return Area;
    }

        // === Detect Fruit (Toggle Button) ===
        //////////////////////////////////////////////////////////////////////////////////////////////////////////
        public boolean detectOrangesNew()     { return D_OrangesNew.getBoolean(false); }
        public boolean detectPeaches()     { return D_Peaches.getBoolean(false); }
        public boolean detectApples()      { return D_Apples.getBoolean(false); }
        public boolean detectMangosteens() { return D_Mangosteens.getBoolean(false); }
        public boolean detectKiwis()       { return D_Kiwis.getBoolean(false); }
        public boolean detectLimes()       { return D_Limes.getBoolean(false); }
        // public boolean detectCustard_Apple()     { return D_Custard_Apple.getBoolean(false); }
        public boolean detectGreen_Lemon()     { return D_Green_Lemon.getBoolean(false); }
        public boolean detectPersimmon()      { return D_Persimmon.getBoolean(false); }
        public boolean detectPassion() { return D_Passion.getBoolean(false); }
        public boolean detectPomegranate()       { return D_Pomegranate.getBoolean(false); }
        public boolean detectYellow_lemon()       { return D_Yellow_lemon.getBoolean(false); }
        public boolean detectGartic()       { return D_Gartic.getBoolean(false); }

    public String getFruitDetect() {
        //////////////////////////////////////////////////////////////////////////////////////////////////////////
        if (D_OrangesNew.getBoolean(false))     return "OrangesNew";
        if (D_Peaches.getBoolean(false))     return "Peaches";
        if (D_Mangosteens.getBoolean(false)) return "Mangosteens";
        if (D_Apples.getBoolean(false))      return "Apples";
        if (D_Kiwis.getBoolean(false))       return "Kiwis";
        if (D_Limes.getBoolean(false))       return "Limes";
        // if (D_Custard_Apple.getBoolean(false))     return "Custard_Apple";
        if (D_Green_Lemon.getBoolean(false))     return "Green_Lemon";
        if (D_Persimmon.getBoolean(false)) return "Persimmon";
        if (D_Passion.getBoolean(false))      return "Passion";
        if (D_Pomegranate.getBoolean(false))       return "Pomegranate";
        if (D_Yellow_lemon.getBoolean(false))       return "Yellow_lemon";
        if (D_Gartic.getBoolean(false))       return "Gartic";
        return null; // ไม่มีผลไม้ไหนที่เปิด
    }

    public String getZoneFruit(int zoneNumber) {
        if (N_OrangesZone.getDouble(0) == zoneNumber)     return "Oranges";
        if (N_PeachesZone.getDouble(0) == zoneNumber)     return "Peaches";
        if (N_ApplesZone.getDouble(0) == zoneNumber)      return "Apples";
        if (N_MangosteensZone.getDouble(0) == zoneNumber) return "Mangosteens";
        if (N_KiwisZone.getDouble(0) == zoneNumber)       return "Kiwis";
        if (N_LimesZone.getDouble(0) == zoneNumber)       return "Limes";
        return null; // ไม่มีผลไม้ในหมายเลขต้นนี้
    }

    public int getFruitZone(String fruitName) {
        switch (fruitName) {
            case "Oranges":     return (int) N_OrangesZone.getDouble(0);
            case "Peaches":     return (int) N_PeachesZone.getDouble(0);
            case "Apples":      return (int) N_ApplesZone.getDouble(0);
            case "Mangosteens": return (int) N_MangosteensZone.getDouble(0);
            case "Kiwis":       return (int) N_KiwisZone.getDouble(0);
            case "Limes":       return (int) N_LimesZone.getDouble(0);
            default:            return 0;
        }
    }

    public String getTreeFruit(int treeNumber) {
        if (OrangesTree.getDouble(0) == treeNumber)     return "Oranges";
        if (PeachesTree.getDouble(0) == treeNumber)     return "Peaches";
        if (ApplesTree.getDouble(0) == treeNumber)      return "Apples";
        if (MangosteensTree.getDouble(0) == treeNumber) return "Mangosteens";
        if (KiwisTree.getDouble(0) == treeNumber)       return "Kiwis";
        if (LimesTree.getDouble(0) == treeNumber)       return "Limes";
        return null; // ไม่มีผลไม้ในหมายเลขต้นนี้
    }

    public int getFruitTree(String fruitName) {
        switch (fruitName) {
            case "Oranges":     return (int) OrangesTree.getDouble(0);
            case "Peaches":     return (int) PeachesTree.getDouble(0);
            case "Apples":      return (int) ApplesTree.getDouble(0);
            case "Mangosteens": return (int) MangosteensTree.getDouble(0);
            case "Kiwis":       return (int) KiwisTree.getDouble(0);
            case "Limes":       return (int) LimesTree.getDouble(0);
            default:            return 0;
        }
    }
    


    public void StopVisionoNew() {
        // 1) หยุดเธรดประมวลผล
        if (visionThread != null && visionThread.isAlive()) {
            visionThread.interrupt();
            try { visionThread.join(200); } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            visionThread = null;
        }
    
        // 2) ปิด sinks/streams (หยุดการรับ–ส่งเฟรม)
        if (cvSink != null)     { cvSink.close();     cvSink = null; }
        if (outputStream != null){ outputStream.close(); outputStream = null; }
        if (maskStream   != null){ maskStream.close();   maskStream   = null; }
    
        // 3) ปิด "ตัวกล้อง" จริง ๆ
        if (camera != null)     { camera.close();     camera = null; }
    }

    public void StopVision() {
        if (visionThread != null && visionThread.isAlive()) {
            visionThread.interrupt();
        }
    }

    
    public double SetTree1_Zone(){
        return Tree1_Zone.getDouble(0.0);
    }
    public double SetTree2_Zone(){
        return Tree2_Zone.getDouble(0.0);
    }
    public double SetTree3_Zone(){
        return Tree3_Zone.getDouble(0.0);
    }
    public double SetTree4_Zone(){
        return Tree4_Zone.getDouble(0.0);
    }
    public double SetTree5_Zone(){
        return Tree5_Zone.getDouble(0.0);
    }
    public double SetTree6_Zone(){
        return Tree6_Zone.getDouble(0.0);
    }
    public double SetTree7_Zone(){
        return Tree7_Zone.getDouble(0.0);
    }
    public double SetTree8_Zone(){
        return Tree8_Zone.getDouble(0.0);
    }



    public double SetOrangesDrop(){
        return OrangesDrop.getDouble(0.0);
    }
    public double SetPeachesDrop(){
        return PeachesDrop.getDouble(0.0);
    }
    public double SetApplesDrop(){
        return ApplesDrop.getDouble(0.0);
    }
    public double SetMangosteensDrop(){
        return MangosteensDrop.getDouble(0.0);
    }
    public double SetKiwisDrop(){
        return KiwisDrop.getDouble(0.0);
    }
    public double SetLimesDrop(){
        return LimesDrop.getDouble(0.0);
    }



    public double SetTree1_Drop(){
        return Tree1_Drop.getDouble(0.0);
    }
    public double SetTree2_Drop(){
        return Tree2_Drop.getDouble(0.0);
    }
    public double SetTree3_Drop(){
        return Tree3_Drop.getDouble(0.0);
    }
    public double SetTree4_Drop(){
        return Tree4_Drop.getDouble(0.0);
    }
    public double SetTree5_Drop(){
        return Tree5_Drop.getDouble(0.0);
    }
    public double SetTree6_Drop(){
        return Tree6_Drop.getDouble(0.0);
    }
    public double SetTree7_Drop(){
        return Tree7_Drop.getDouble(0.0);
    }
    public double SetTree8_Drop(){
        return Tree8_Drop.getDouble(0.0);
    }


    @Override
    public void periodic() {
        if (show)
        {
            H_Min.setDouble(hMin.getDouble(0));
            H_Max.setDouble(hMax.getDouble(179));
            S_Min.setDouble(sMin.getDouble(0));
            S_Max.setDouble(sMax.getDouble(255));
            V_Min.setDouble(vMin.getDouble(0));
            V_Max.setDouble(vMax.getDouble(255));
        }
        // name_furit.setString(getDetectedFruit());
    }

}
