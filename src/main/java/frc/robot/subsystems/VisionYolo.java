// package frc.robot.subsystems;

// import java.io.BufferedReader;
// import java.io.File;
// import java.io.FileReader;
// import java.nio.charset.StandardCharsets;
// import java.util.ArrayList;
// import java.util.List;

// import org.opencv.core.*;
// import org.opencv.dnn.Dnn;
// import org.opencv.dnn.Net;
// import org.opencv.imgproc.Imgproc;

// import edu.wpi.cscore.CvSink;
// import edu.wpi.cscore.CvSource;
// import edu.wpi.cscore.UsbCamera;
// import edu.wpi.first.cameraserver.CameraServer;
// import edu.wpi.first.wpilibj.Filesystem;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

// /**
//  * Minimal YOLOv4-tiny (OpenCV DNN) for FRC Java:
//  * - เปิดกล้อง USB
//  * - รันโมเดล YOLOv4-tiny
//  * - ตีกรอบ + label + พิกัดศูนย์กลาง (cx, cy)
//  * - ส่งสตรีม "YOLO" กลับไปที่ Dashboard
//  */
// public class VisionYolo {
//     // ======= ตั้งค่าโมเดล =======
//     private static final String YOLO_DIR = "yolo";
//     private static final String CFG_NAME = "yolov4-tiny-custom.cfg";
//     private static final String WEI_NAME = "yolov4-tiny-custom_last.weights";
//     private static final String NMS_NAME = "obj.names";

//     private static final int SIZE = 416;    // ให้ตรงกับตอนเทรน
//     private static final float CONF_TH = 0.25f;
//     private static final float NMS_TH  = 0.45f;

//     private static Thread visionThread;
//     private static volatile boolean running = false;

//     public static void start() {
//         if (running) return;

//         // โหลด OpenCV
//         try {
//             System.loadLibrary(Core.NATIVE_LIBRARY_NAME);
//         } catch (UnsatisfiedLinkError e) {
//             System.err.println("[ERR] Cannot load OpenCV native lib: " + e);
//             return;
//         }

//         running = true;
//         visionThread = new Thread(() -> {
//             // ---------- เตรียมไฟล์โมเดลจากโฟลเดอร์ deploy ----------
//             File deploy = Filesystem.getDeployDirectory();
//             File cfg = new File(deploy, YOLO_DIR + File.separator + CFG_NAME);
//             File wei = new File(deploy, YOLO_DIR + File.separator + WEI_NAME);
//             File nms = new File(deploy, YOLO_DIR + File.separator + NMS_NAME);

//             System.out.println("[INFO] Using files:");
//             System.out.println("  CFG: " + cfg.getAbsolutePath());
//             System.out.println("  WEI: " + wei.getAbsolutePath());
//             System.out.println("  NMS: " + nms.getAbsolutePath());

//             // ---------- โหลด labels ----------
//             List<String> classNames = loadNames(nms);
//             if (classNames.isEmpty()) {
//                 System.err.println("[ERR] No class names loaded.");
//                 running = false;
//                 return;
//             }

//             // ---------- โหลดโมเดล ----------
//             Net net;
//             try {
//                 net = Dnn.readNetFromDarknet(cfg.getAbsolutePath(), wei.getAbsolutePath());
//                 // ใช้ CPU
//                 net.setPreferableBackend(Dnn.DNN_BACKEND_OPENCV);
//                 net.setPreferableTarget(Dnn.DNN_TARGET_CPU);
//             } catch (Exception e) {
//                 System.err.println("[ERR] Cannot load YOLO network: " + e.getMessage());
//                 running = false;
//                 return;
//             }

//             // ---------- เปิดกล้อง ----------
//             UsbCamera camera = CameraServer.getInstance().startAutomaticCapture();
//             camera.setResolution(1280, 720); // ลดได้เป็น 640x480 เพื่อความลื่น
//             camera.setFPS(15);

//             CvSink cvSink = CameraServer.getInstance().getVideo();
//             CvSource outputStream = CameraServer.getInstance().putVideo("YOLO", 1280, 720);

//             Mat frame = new Mat();
//             Mat blob = new Mat();
//             List<Mat> outs = new ArrayList<>();
//             List<String> outNames = net.getUnconnectedOutLayersNames();

//             System.out.println("[OK] Vision thread started. Press DISABLE to stop.");

//             while (running) {
//                 long time = cvSink.grabFrame(frame);
//                 if (time == 0) {
//                     // ถ้าอ่านภาพไม่ได้ ส่งภาพเดิมกลับไปเพื่อไม่ให้ stream ตาย
//                     outputStream.notifyError(cvSink.getError());
//                     continue;
//                 }

//                 int w = frame.width();
//                 int h = frame.height();

//                 // -------- blob + forward --------
//                 Size sz = new Size(SIZE, SIZE);
//                 blob = Dnn.blobFromImage(frame, 1.0/255.0, sz, new Scalar(0,0,0), true, false);
//                 net.setInput(blob);
//                 outs.clear();
//                 net.forward(outs, outNames);

//                 // -------- parse detections --------
//                 List<Rect> boxes = new ArrayList<>();
//                 List<Float> confs = new ArrayList<>();
//                 List<Integer> classIds = new ArrayList<>();

//                 for (Mat out : outs) {
//                     // แต่ละ row = detection (cx, cy, bw, bh, objectness, scores...)
//                     for (int i = 0; i < out.rows(); i++) {
//                         Mat row = out.row(i);
//                         // clone เป็น float[]
//                         float[] data = new float[(int)row.total()];
//                         row.get(0, 0, data);

//                         float objectness = data[4];
//                         int numClasses = data.length - 5;

//                         int bestClassId = -1;
//                         float bestScore = 0f;
//                         for (int c = 0; c < numClasses; c++) {
//                             float score = data[5 + c];
//                             if (score > bestScore) {
//                                 bestScore = score;
//                                 bestClassId = c;
//                             }
//                         }

//                         float conf = objectness * bestScore;
//                         if (conf >= CONF_TH && bestClassId >= 0) {
//                             float cx = data[0] * w;
//                             float cy = data[1] * h;
//                             float bw = data[2] * w;
//                             float bh = data[3] * h;
//                             int x = (int)(cx - bw/2);
//                             int y = (int)(cy - bh/2);
//                             boxes.add(new Rect(x, y, (int)bw, (int)bh));
//                             confs.add(conf);
//                             classIds.add(bestClassId);
//                         }
//                     }
//                 }

//                 // -------- NMS --------
//                 MatOfRect rects = new MatOfRect();
//                 rects.fromList(boxes);

//                 float[] confArray = new float[confs.size()];
//                 for (int i = 0; i < confs.size(); i++) confArray[i] = confs.get(i);
//                 MatOfFloat confidences = new MatOfFloat(confArray);

//                 MatOfInt indices = new MatOfInt();
//                 Dnn.NMSBoxes(rects.toList(), confs, CONF_TH, NMS_TH, indices);

//                 // -------- วาดผลลัพธ์ --------
//                 int[] idx = indices.toArray();
//                 for (int i : idx) {
//                     Rect r = boxes.get(i);
//                     // ปรับไม่ให้ทะลุขอบภาพ
//                     int x = Math.max(0, r.x);
//                     int y = Math.max(0, r.y);
//                     int bw = Math.min(r.width,  w - x);
//                     int bh = Math.min(r.height, h - y);
//                     Rect box = new Rect(x, y, bw, bh);

//                     Imgproc.rectangle(frame, box, new Scalar(0, 255, 0), 2);

//                     String name = (classIds.get(i) < classNames.size()) ?
//                             classNames.get(classIds.get(i)) : ("id:" + classIds.get(i));
//                     String label = String.format("%s %.2f", name, confs.get(i));
//                     int baseY = Math.max(0, y - 7);
//                     Imgproc.putText(frame, label, new Point(x, baseY),
//                             Imgproc.FONT_HERSHEY_SIMPLEX, 0.6, new Scalar(0,0,0), 3);
//                     Imgproc.putText(frame, label, new Point(x, baseY),
//                             Imgproc.FONT_HERSHEY_SIMPLEX, 0.6, new Scalar(255,255,255), 1);

//                     // ตำแหน่งศูนย์กลาง (cx, cy)
//                     int cx = x + bw/2;
//                     int cy = y + bh/2;
//                     Imgproc.circle(frame, new Point(cx, cy), 4, new Scalar(255, 0, 0), -1);
//                     // โชว์พิกัดบนภาพ และโยนขึ้น SmartDashboard
//                     String pos = "cx=" + cx + ", cy=" + cy;
//                     Imgproc.putText(frame, pos, new Point(x, Math.min(h-10, y + bh + 20)),
//                             Imgproc.FONT_HERSHEY_SIMPLEX, 0.5, new Scalar(255,255,0), 1);

//                     SmartDashboard.putNumber("YOLO/" + name + "/cx", cx);
//                     SmartDashboard.putNumber("YOLO/" + name + "/cy", cy);
//                     SmartDashboard.putNumber("YOLO/" + name + "/conf", confs.get(i));
//                 }

//                 // ส่งภาพออก
//                 outputStream.putFrame(frame);
//             }

//             System.out.println("[INFO] Vision thread stopped.");
//         }, "VisionYoloThread");

//         visionThread.setDaemon(true);
//         visionThread.start();
//     }

//     public static void stop() {
//         running = false;
//     }

//     private static List<String> loadNames(File file) {
//         List<String> out = new ArrayList<>();
//         try (BufferedReader br = new BufferedReader(new FileReader(file, StandardCharsets.UTF_8))) {
//             String line;
//             while ((line = br.readLine()) != null) {
//                 line = line.trim();
//                 if (!line.isEmpty()) out.add(line);
//             }
//             System.out.println("[INFO] classes = " + out.size() + " " + out);
//         } catch (Exception e) {
//             System.err.println("[ERR] read names: " + e.getMessage());
//         }
//         return out;
//     }
// }
