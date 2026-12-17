#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""统一视觉：红绿灯 + 人物 + 车牌 OCR。"""
from __future__ import print_function

import gc
import json
import os
import threading
import time
from datetime import datetime

import cv2
import numpy as np
import rospkg
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, Bool

try:
    from ultralytics import YOLO
except Exception as exc:
    YOLO = None
    _YOLO_ERROR = exc

try:
    from paddleocr import PaddleOCR
except Exception as exc:
    PaddleOCR = None
    _OCR_ERROR = exc


# ================= 配置 =================
IMAGE_TOPIC = "/camera/image_raw"
WINDOW_NAME = "View 实时检测"

# 包内相对路径：以 min_robot 包根目录为基准
PKG_DIR = rospkg.RosPack().get_path("min_robot")
OUTPUT_DIR = os.path.join(PKG_DIR, "outputs")
PEOPLE_SAVE_DIR = os.path.join(OUTPUT_DIR, "people")
CAR_SAVE_DIR    = os.path.join(OUTPUT_DIR, "car")

TRAFFIC_MODEL = os.path.join(PKG_DIR, "models", "weights", "traffic_light_best.pt")
PEOPLE_MODEL  = os.path.join(PKG_DIR, "models", "weights", "people_best.pt")

CONF_THRES  = 0.35
INFER_SIZE  = 320
WIN_W, WIN_H = 960, 540

PEOPLE_STOP_SECONDS = 2.0
CAR_STOP_SECONDS    = 5.0

# ★ 车牌 OCR 推理间隔（秒）
OCR_INTERVAL = 1.5

TRAFFIC_WAIT_POINTS = {1, 14}
A_STREET_POINTS = {3, 6, 9}
B_STREET_POINTS = {10, 13}
PEOPLE_POINTS = A_STREET_POINTS | B_STREET_POINTS

CAR_POINTS = {17: 1, 18: 2, 19: 3}
WARMUP_POINTS = {16}

LAST_POINT = max(TRAFFIC_WAIT_POINTS | PEOPLE_POINTS | set(CAR_POINTS.keys()))

TRAFFIC_CLASSES = {1: "黄灯", 4: "红灯", 5: "绿灯"}
PEOPLE_CLASSES  = {0: "社区人员", 1: "非社区人员"}
PEOPLE_COLORS   = {0: (0, 255, 0), 1: (0, 0, 255)}
TRAFFIC_COLORS  = {1: (0, 255, 255), 4: (0, 0, 255), 5: (0, 255, 0)}
# =======================================


def imgmsg_to_cv2(msg):
    dtype = np.dtype('uint8')
    img = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.width, -1)
    if msg.encoding == 'rgb8':
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img[:, :, :3]


def iou(a, b):
    x1 = max(a[0], b[0]); y1 = max(a[1], b[1])
    x2 = min(a[2], b[2]); y2 = min(a[3], b[3])
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    aa = max(1, (a[2] - a[0]) * (a[3] - a[1]))
    ab = max(1, (b[2] - b[0]) * (b[3] - b[1]))
    return inter / float(aa + ab - inter + 1e-6)


def containment(a, b):
    """小框被大框包含的比例"""
    x1 = max(a[0], b[0]); y1 = max(a[1], b[1])
    x2 = min(a[2], b[2]); y2 = min(a[3], b[3])
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    if inter == 0:
        return 0.0
    aa = max(1, (a[2] - a[0]) * (a[3] - a[1]))
    ab = max(1, (b[2] - b[0]) * (b[3] - b[1]))
    smaller = min(aa, ab)
    return inter / float(smaller + 1e-6)


def nms_dedup(detections, iou_thresh=0.45, contain_thresh=0.60):
    """跨类别 + 包含关系 NMS"""
    if not detections:
        return []
    sorted_dets = sorted(detections, key=lambda x: x[1], reverse=True)
    keep = []
    for det in sorted_dets:
        bbox = det[2:6]
        conflict = False
        for k in keep:
            kbox = k[2:6]
            if iou(kbox, bbox) > iou_thresh:
                conflict = True
                break
            if containment(kbox, bbox) > contain_thresh:
                conflict = True
                break
        if not conflict:
            keep.append(det)
    return keep


class ViewDetector(object):
    def __init__(self):
        rospy.init_node("view_detector", anonymous=True)

        if YOLO is None:
            rospy.logerr("无法导入 ultralytics: %s", _YOLO_ERROR)
            raise RuntimeError("ultralytics 导入失败")

        os.makedirs(PEOPLE_SAVE_DIR, exist_ok=True)
        os.makedirs(CAR_SAVE_DIR, exist_ok=True)

        rospy.loginfo("加载红绿灯模型: %s", TRAFFIC_MODEL)
        self.traffic_model = YOLO(TRAFFIC_MODEL)
        rospy.loginfo("红绿灯类别: %s", self.traffic_model.names)

        rospy.loginfo("加载人物模型: %s", PEOPLE_MODEL)
        self.people_model = YOLO(PEOPLE_MODEL)
        rospy.loginfo("人物类别: %s", self.people_model.names)

        self.ocr = None
        self.ocr_loading = False
        self.last_ocr_time = 0.0        # ★ OCR 时间戳
        self.ocr_thread = None          # ★ OCR 独立线程
        self.ocr_running = False        # ★ OCR 线程运行标志

        self.lock = threading.Lock()
        self.latest_frame = None
        self.latest_boxes = []
        self.ocr_display = None
        self.last_result = {"frame_id": 0, "point": 0, "detections": [], "count": 0}

        self.frame_id = 0
        self.last_time = time.time()
        self.fps = 0.0
        self.running = True

        self.current_point = 0
        self.arrived_point = 0
        self.waiting_green = False
        self.model_released = False
        self.saved_points = set()

        self.green_pub = rospy.Publisher('/traffic_green', Bool, queue_size=2, latch=True)

        rospy.Subscriber(IMAGE_TOPIC, Image, self.image_callback,
                         queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber('/patrol_current_point', Int32, self.current_callback, queue_size=1)
        rospy.Subscriber('/patrol_arrived_point', Int32, self.arrived_callback, queue_size=10)

        self.infer_thread = threading.Thread(target=self.inference_loop, daemon=True)
        self.infer_thread.start()

        self._warmup_thread = threading.Thread(target=self._warmup_ocr, daemon=True)
        self._warmup_thread.start()

        rospy.loginfo("红绿灯点: %s", TRAFFIC_WAIT_POINTS)
        rospy.loginfo("A街人物点: %s  B街人物点: %s", A_STREET_POINTS, B_STREET_POINTS)
        rospy.loginfo("车牌点: %s", CAR_POINTS)

    def _warmup_ocr(self):
        rospy.loginfo("🔥 后台预热 PaddleOCR...")
        if self._ensure_ocr():
            rospy.loginfo("🔥 PaddleOCR 预热完成")
        else:
            rospy.logwarn("🔥 PaddleOCR 预热失败")

    def _ensure_ocr(self):
        if self.ocr is not None:
            return True
        if PaddleOCR is None:
            rospy.logwarn("PaddleOCR 不可用: %s", _OCR_ERROR)
            return False
        if self.ocr_loading:
            return False
        self.ocr_loading = True
        try:
            rospy.loginfo("加载 PaddleOCR 2.7...")
            self.ocr = PaddleOCR(use_angle_cls=True, lang="ch", show_log=False)
            rospy.loginfo("✅ PaddleOCR 已加载")
            return True
        except Exception as e:
            rospy.logwarn(f"PaddleOCR 加载失败: {e}")
            return False
        finally:
            self.ocr_loading = False

    def _ocr_loop(self):
        """★ OCR 独立线程：只在车牌点跑 OCR，不阻塞主推理"""
        rate = rospy.Rate(2)    # OCR 每 0.5s 检查一次
        while not rospy.is_shutdown() and self.running and self.ocr_running:
            point = self.current_point
            if point not in CAR_POINTS:
                rate.sleep()
                continue

            # 取最新帧
            with self.lock:
                frame = None if self.latest_frame is None else self.latest_frame.copy()
            if frame is None:
                rate.sleep()
                continue

            now = time.time()
            if now - self.last_ocr_time < OCR_INTERVAL:
                rate.sleep()
                continue

            self.last_ocr_time = now
            try:
                items, annotated = self.run_ocr(frame)
                with self.lock:
                    self.ocr_display = annotated
                    self.last_result = {
                        "frame_id": self.frame_id,
                        "point": point,
                        "slot": CAR_POINTS.get(point, 0),
                        "detections": items,
                        "count": len(items),
                    }
            except Exception as e:
                rospy.logwarn_throttle(5.0, f"OCR 失败: {e}")

            rate.sleep()

    def current_callback(self, msg):
        p = int(msg.data)
        if p != self.current_point:
            self.current_point = p
            with self.lock:
                self.latest_boxes = []
                self.ocr_display = None
            rospy.loginfo(f"导航去往点 {p}")

    def arrived_callback(self, msg):
        p = int(msg.data)
        self.arrived_point = p
        rospy.loginfo(f"✅ 导航完成点 {p}")

        if p in TRAFFIC_WAIT_POINTS:
            self.waiting_green = True
            rospy.loginfo(f"🚦 点 {p} 完成，开始等绿灯...")

        if p in PEOPLE_POINTS and p not in self.saved_points:
            rospy.loginfo(f"📸 点 {p} 触发保存（{PEOPLE_STOP_SECONDS}s 后）")
            rospy.Timer(rospy.Duration(PEOPLE_STOP_SECONDS),
                        lambda _e, pt=p: self.save_people(pt),
                        oneshot=True)

        if p in CAR_POINTS and p not in self.saved_points:
            rospy.loginfo(f"🚗 点 {p}（{CAR_POINTS[p]}号位）触发保存（{CAR_STOP_SECONDS}s 后）")
            rospy.Timer(rospy.Duration(CAR_STOP_SECONDS),
                        lambda _e, pt=p: self.save_car(pt),
                        oneshot=True)

    def image_callback(self, msg):
        if not self.running:
            return
        try:
            frame = imgmsg_to_cv2(msg)
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "图像解码失败: %s", exc)
            return
        self.frame_id += 1
        with self.lock:
            self.latest_frame = frame

    def release_model(self):
        rospy.loginfo("♻️ 释放模型资源...")
        self.ocr_running = False
        rospy.sleep(0.2)
        try:
            self.traffic_model = None
            self.people_model = None
            self.ocr = None
            gc.collect()
            self.model_released = True
            with self.lock:
                self.latest_boxes = []
                self.ocr_display = None
                self.last_result = {
                    "frame_id": self.frame_id,
                    "point": self.current_point,
                    "detections": [],
                    "count": 0,
                }
            rospy.loginfo("✅ 模型已释放，框已清空")
        except Exception as exc:
            rospy.logwarn(f"释放模型失败: {exc}")

    def save_people(self, point):
        with self.lock:
            frame = None if self.latest_frame is None else self.latest_frame.copy()
            items = list(self.last_result.get("detections", []))
            boxes = list(self.latest_boxes)

        if frame is None:
            rospy.logwarn(f"点 {point} 无画面")
            return

        annotated = frame.copy()
        for cls_id, conf, x1, y1, x2, y2 in boxes:
            color = PEOPLE_COLORS.get(cls_id, (0, 255, 0))
            cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 2)
            label = PEOPLE_CLASSES.get(cls_id, "")
            if label:
                cv2.putText(annotated, "%s %.2f" % (label, conf),
                            (x1, max(20, y1 - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        region = "A街" if point in A_STREET_POINTS else "B街"
        ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        base = f"point_{point:02d}_{region}_{ts}"

        cv2.imwrite(os.path.join(PEOPLE_SAVE_DIR, base + ".jpg"),
                    frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        cv2.imwrite(os.path.join(PEOPLE_SAVE_DIR, base + "_annotated.jpg"),
                    annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 95])

        payload = {
            "schema_version": 1,
            "point": point,
            "region": region,
            "created_at": datetime.now().strftime("%Y-%m-%dT%H:%M:%S"),
            "models": {"renwu": items},
            "count": len(items),
        }
        with open(os.path.join(PEOPLE_SAVE_DIR, base + ".json"),
                  "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)

        self.saved_points.add(point)
        with self.lock:
            self.latest_boxes = []
            self.last_result = {
                "frame_id": self.frame_id,
                "point": point,
                "detections": [],
                "count": 0,
            }

        rospy.loginfo(f"✅ 点 {point} 已保存: {base}，框已清空")

    def save_car(self, point):
        with self.lock:
            frame = None if self.latest_frame is None else self.latest_frame.copy()
            ocr_img = None if self.ocr_display is None else self.ocr_display.copy()
            items = list(self.last_result.get("detections", []))

        if frame is None:
            rospy.logwarn(f"点 {point} 无画面")
            return

        slot = CAR_POINTS[point]
        ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        base = f"car_{slot}_{ts}"

        cv2.imwrite(os.path.join(CAR_SAVE_DIR, base + ".jpg"),
                    frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        if ocr_img is not None:
            cv2.imwrite(os.path.join(CAR_SAVE_DIR, base + "_ocr.jpg"),
                        ocr_img, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
            rospy.loginfo(f"  ✅ 已保存 OCR 带框图: {base}_ocr.jpg")
        else:
            rospy.logwarn(f"  ⚠️ ocr_display 为空，只保存原图")

        payload = {
            "schema_version": 1,
            "point": point,
            "slot": slot,
            "created_at": datetime.now().strftime("%Y-%m-%dT%H:%M:%S"),
            "models": {"ocr": items},
            "count": len(items),
        }
        with open(os.path.join(CAR_SAVE_DIR, base + ".json"),
                  "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)

        self.saved_points.add(point)
        with self.lock:
            self.ocr_display = None
            self.last_result = {
                "frame_id": self.frame_id,
                "point": point,
                "detections": [],
                "count": 0,
            }

        rospy.loginfo(f"✅ {slot}号停车位已保存: {base}")

    def run_ocr(self, frame):
        if not self._ensure_ocr():
            return [], frame.copy()
        try:
            result = self.ocr.ocr(frame, cls=True)
            lines = result[0] if result else []
            items = []
            annotated = frame.copy()
            for line in lines or []:
                try:
                    points = line[0]
                    text, score = line[1][0], float(line[1][1])
                    if score < 0.5:
                        continue
                    pts = [(int(p[0]), int(p[1])) for p in points]
                    x1 = min(p[0] for p in pts); y1 = min(p[1] for p in pts)
                    x2 = max(p[0] for p in pts); y2 = max(p[1] for p in pts)
                    items.append({
                        "class_id": -1,
                        "label": text,
                        "confidence": round(score, 3),
                        "bbox": [x1, y1, x2, y2],
                    })
                    cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 255), 2)
                    cv2.putText(annotated, text, (x1, max(20, y1 - 5)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                except Exception:
                    continue
            return items, annotated
        except Exception as e:
            rospy.logwarn_throttle(5.0, f"OCR 失败: {e}")
            return [], frame.copy()

    def inference_loop(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and self.running:
            if (self.traffic_model is None and self.people_model is None
                    and self.ocr is None):
                rate.sleep()
                continue

            with self.lock:
                frame = None if self.latest_frame is None else self.latest_frame.copy()
                point = self.current_point

            if frame is None:
                rate.sleep()
                continue

            # 预热点位
            if point in WARMUP_POINTS:
                if self.ocr is None and not self.ocr_loading:
                    rospy.loginfo(f"🔥 点 {point} 触发 OCR 预热")
                    threading.Thread(target=self._ensure_ocr, daemon=True).start()
                rate.sleep()
                continue

            # ★ 车牌点：OCR 走独立线程，主推理不阻塞
            if point in CAR_POINTS:
                # 启动 OCR 线程（如果还没启动）
                if self.ocr_thread is None or not self.ocr_thread.is_alive():
                    self.ocr_running = True
                    self.ocr_thread = threading.Thread(
                        target=self._ocr_loop, daemon=True)
                    self.ocr_thread.start()
                    rospy.loginfo("🚗 OCR 独立线程已启动")
                rate.sleep()
                continue

            # 红绿灯 / 人物
            if point in TRAFFIC_WAIT_POINTS:
                model = self.traffic_model
                classes = TRAFFIC_CLASSES
                keep = set(TRAFFIC_CLASSES.keys())
            elif point in PEOPLE_POINTS:
                model = self.people_model
                classes = PEOPLE_CLASSES
                keep = set(PEOPLE_CLASSES.keys())
            else:
                # 离开车牌点 → 停 OCR 线程
                if self.ocr_running:
                    self.ocr_running = False
                    rospy.loginfo("🚗 离开车牌点，OCR 线程停止")
                with self.lock:
                    if self.latest_boxes:
                        self.latest_boxes = []
                        self.last_result = {
                            "frame_id": self.frame_id,
                            "point": point,
                            "detections": [],
                            "count": 0,
                        }
                rate.sleep()
                continue

            if model is None:
                rate.sleep()
                continue

            try:
                results = model(frame, imgsz=INFER_SIZE,
                                conf=CONF_THRES,
                                iou=0.85,
                                max_det=50,
                                verbose=False)
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "推理失败: %s", exc)
                rate.sleep()
                continue

            detections = []
            has_green = False
            for r in results or []:
                if r.boxes is None:
                    continue
                for box in r.boxes:
                    cls_id = int(box.cls[0])
                    if cls_id not in keep:
                        continue
                    conf = float(box.conf[0])
                    if conf < CONF_THRES:
                        continue
                    x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                    detections.append((cls_id, conf, x1, y1, x2, y2))
                    if cls_id == 5:
                        has_green = True

            # ★ NMS 去重
            detections = nms_dedup(detections)
            smoothed = list(detections)

            items = []
            for cls_id, conf, x1, y1, x2, y2 in smoothed:
                items.append({
                    "class_id": cls_id,
                    "label": classes.get(cls_id, str(cls_id)),
                    "confidence": round(conf, 3),
                    "bbox": [x1, y1, x2, y2],
                })

            with self.lock:
                self.latest_boxes = smoothed
                self.last_result = {
                    "frame_id": self.frame_id,
                    "point": point,
                    "detections": items,
                    "count": len(items),
                }

            if self.waiting_green:
                if has_green:
                    rospy.loginfo("🟢 检测到绿灯，发送通过信号")
                    self.green_pub.publish(Bool(data=True))
                    self.waiting_green = False
                    with self.lock:
                        self.latest_boxes = []
                    if point == LAST_POINT and not self.model_released:
                        self.release_model()
                else:
                    self.green_pub.publish(Bool(data=False))
            else:
                self.green_pub.publish(Bool(data=False))

            rate.sleep()

    def run_display(self):
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW_NAME, WIN_W, WIN_H)

        rate = rospy.Rate(30)
        while not rospy.is_shutdown() and self.running:
            with self.lock:
                frame = None if self.latest_frame is None else self.latest_frame.copy()
                boxes = list(self.latest_boxes)
                ocr_img = None if self.ocr_display is None else self.ocr_display.copy()
                point = self.current_point
                arrived = self.arrived_point
                waiting = self.waiting_green
                n = len(self.last_result.get("detections", []))

            if frame is None:
                img = np.zeros((360, 640, 3), dtype=np.uint8)
                cv2.putText(img, "Waiting...", (18, 180),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 255), 2)
            elif point in CAR_POINTS and ocr_img is not None:
                img = ocr_img
            else:
                img = frame.copy()
                for cls_id, conf, x1, y1, x2, y2 in boxes:
                    if point in TRAFFIC_WAIT_POINTS:
                        color = TRAFFIC_COLORS.get(cls_id, (0, 255, 0))
                        label = TRAFFIC_CLASSES.get(cls_id, "")
                    else:
                        color = PEOPLE_COLORS.get(cls_id, (0, 255, 0))
                        label = PEOPLE_CLASSES.get(cls_id, "")
                    cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
                    if label:
                        cv2.putText(img, "%s %.2f" % (label, conf),
                                    (x1, max(20, y1 - 5)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

                status = "等绿灯中" if waiting else "正常"
                if self.model_released:
                    status = "模型已释放"
                cv2.putText(img, f"Point:{point} Arrived:{arrived} [{status}]",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0, 255, 0), 2, cv2.LINE_AA)
                cv2.putText(img, f"Obj: {n}  FPS: {self.fps:.1f}",
                            (10, 60), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0, 255, 0), 2, cv2.LINE_AA)

            now = time.time()
            dt = now - self.last_time
            self.last_time = now
            if dt > 0:
                self.fps = 0.9 * self.fps + 0.1 * (1.0 / dt)

            cv2.imshow(WINDOW_NAME, img)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                self.running = False
                break
            rate.sleep()
        cv2.destroyAllWindows()


def main():
    detector = ViewDetector()
    try:
        detector.run_display()
    except KeyboardInterrupt:
        rospy.loginfo("收到 Ctrl+C")
    finally:
        detector.running = False
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

