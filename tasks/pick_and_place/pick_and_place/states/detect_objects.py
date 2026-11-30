import threading
import time
import numpy as np

import yasmin
import yasmin_ros

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.duration import Duration as ROS2Duration
from rclpy.time import Time as ROS2Time
from rclpy.action import ActionClient

import tf2_ros
from tf2_geometry_msgs import do_transform_point
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Point, PointStamped

from lasr_vision_interfaces.srv import OpenVocabDetect
from lasr_vision_interfaces.msg import Detection3D

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration as DurationMsg

from pick_and_place.vlm_classifier import verify_crop, rename_crop, yes_no
from pick_and_place import referee_view
from pick_and_place import table_area


class DetectObjects(yasmin.State):
    """
    Detects groceries on the table using OPEN-VOCABULARY detection
    (lasr_vision_open_vocabulary) instead of closed COCO-YOLO.

    1. Tilt head down so the camera sees the table.
    2. Call open_vocab/detect with configured grocery queries + low thresholds.
    3. Clean labels: map returned phrase ("cup box") → matching query ("cup").
    4. Class-agnostic NMS: drop overlapping duplicates (kills stacked boxes).
    5. VLM naming: a local VLM (Ollama) names each kept crop (replaces CLIP).
    6. Project each kept box centre → 3D via depth + TF (for manipulation later).

    ROS 2 params:
        pick_and_place.objects — query words (COMMON NOUNS). Empty → default.

    Blackboard outputs:
        detected_objects : List[Detection3D]
    """

    HEAD_PAN_JOINT = "head_1_joint"
    HEAD_TILT_JOINT = "head_2_joint"
    HEAD_TILT_DOWN = -0.4     # default; config pick_and_place.head_tilt overrides it (-0.6 looked too low)

    RGB_TOPIC = "/head_front_camera/rgb/image_raw"
    DEPTH_TOPIC = "/head_front_camera/depth/image_raw"
    INFO_TOPIC = "/head_front_camera/rgb/camera_info"

    DEFAULT_QUERIES = ["cup", "can", "bottle", "bowl", "apple"]
    BOX_THRESHOLD = 0.35    # tuned on the real robot (tuner), 2026-11-17
    TEXT_THRESHOLD = 0.35   # 0.10 glued several query names into one phrase; 0.35 tuned on the robot
    NMS_IOU = 0.5

    # ── VLM check (Ollama). The name comes from DINO + object_names; the VLM says yes/no,
    #    and after a "no" may change the name in the background (only if it picks AND confirms one).
    #    Run clip_rerank:=false in the launch — the VLM replaces CLIP here.
    VLM_ENABLE = False
    VLM_MODEL = "qwen2.5vl:3b"   # yes/no check only; moondream ignores the image
    VLM_HOST = "http://localhost:11434"
    VLM_TIMEOUT = 60.0

    def __init__(self):
        super().__init__(outcomes=["succeeded", "failed"])
        self.add_output_key("detected_objects")
        self.add_input_key("handled_names")   # names dealt with earlier this run

        self.node = yasmin_ros.logger_node
        self.bridge = CvBridge()

        try:
            q = list(
                self.node.get_parameter("pick_and_place.objects")
                .get_parameter_value()
                .string_array_value
            )
            self._queries = q or list(self.DEFAULT_QUERIES)
        except Exception:
            self._queries = list(self.DEFAULT_QUERIES)
        # a short name per query (same order as pick_and_place.objects): "red coca cola can" -> "coke"
        try:
            n = list(self.node.get_parameter("pick_and_place.object_names")
                     .get_parameter_value().string_array_value)
        except Exception:
            n = []
        self._names = dict(zip(self._queries, n)) if len(n) == len(self._queries) else {}
        try:   # config pick_and_place.vlm: true -> the VLM double-checks each name
            self.VLM_ENABLE = bool(self.node.get_parameter("pick_and_place.vlm").value)
        except Exception:
            pass

        self._found_before = False   # an earlier round found objects
        self._empty = 0              # empty looks in a row since then
        self._rgb = None
        self._depth = None
        self._info = None
        cam_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.node.create_subscription(Image, self.RGB_TOPIC, self._rgb_cb, cam_qos)
        self.node.create_subscription(Image, self.DEPTH_TOPIC, self._depth_cb, cam_qos)
        self.node.create_subscription(
            CameraInfo, self.INFO_TOPIC, self._info_cb, cam_qos
        )

        self._tf = tf2_ros.Buffer(cache_time=ROS2Duration(seconds=30))
        self._tf_listener = tf2_ros.TransformListener(self._tf, self.node)

        self._ovd = self.node.create_client(OpenVocabDetect, "open_vocab/detect")
        referee_view.start(self.node)   # /referee_view exists from the start
        self._head = ActionClient(
            self.node, FollowJointTrajectory,
            "/head_controller/follow_joint_trajectory",
        )

    # ── camera callbacks ──
    def _rgb_cb(self, m):
        self._rgb = m

    def _depth_cb(self, m):
        self._depth = m

    def _info_cb(self, m):
        self._info = m

    # ── head ──
    def _tilt(self):
        """Head tilt for the table: config pick_and_place.head_tilt, read every time (settable live)."""
        try:
            v = self.node.get_parameter("pick_and_place.head_tilt").value
            if v is not None:
                return float(v)
        except Exception:
            pass
        return self.HEAD_TILT_DOWN

    def _look_down(self):
        if not self._head.wait_for_server(timeout_sec=5.0):
            yasmin.YASMIN_LOG_WARN("head controller unavailable; skipping look-down")
            return
        pt = JointTrajectoryPoint()
        tilt = self._tilt()
        pt.positions = [0.0, tilt]   # straight ahead (the Gazebo table needed -0.3)
        pt.time_from_start = DurationMsg(sec=2)
        traj = JointTrajectory()
        traj.joint_names = [self.HEAD_PAN_JOINT, self.HEAD_TILT_JOINT]
        traj.points = [pt]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self._head.send_goal_async(goal)
        yasmin.YASMIN_LOG_INFO(f"Tilting head to {tilt:.2f} rad to look at the table…")
        time.sleep(3.0)

    # ── helpers ──
    @staticmethod
    def _wait_future(future, timeout=120.0):
        start = time.time()
        while not future.done():
            if time.time() - start > timeout:
                return None
            time.sleep(0.05)
        try:
            return future.result()
        except Exception:
            return None

    def _rename_doubted(self, rgb, items, cands):
        """Background thread: the VLM said "no" to these objects. For each, the VLM picks a name
        from the list and must confirm it with "yes"; only then the name changes. The robot
        handles these objects last, so this usually finishes before it gets to them."""
        for d3, box in items:
            old = d3.name
            try:
                new = rename_crop(rgb, box, old, cands, model=self.VLM_MODEL,
                                  host=self.VLM_HOST, timeout=self.VLM_TIMEOUT)
            except Exception as e:
                new = None
                yasmin.YASMIN_LOG_WARN(f"VLM rename of {old} failed: {e}")
            if new:
                d3.name = new
                yasmin.YASMIN_LOG_INFO(f"VLM rename: {old} -> {new} (picked and confirmed)")
            else:
                yasmin.YASMIN_LOG_INFO(f"VLM rename: kept {old} (no other name confirmed)")

    def _clean_label(self, phrase):
        """The query the detector's phrase is about: the one sharing most words with it (the
        phrase can drop words, "red coca cola" for "red coca cola can", or be a word piece,
        "pring" for "pringles"), as its short name; "" if it matches none."""
        words = {w.strip("#") for w in phrase.lower().split()}
        words = {w for w in words if len(w) >= 3}

        def score(q):
            qw = q.lower().split()
            return sum(1 for w in words if any(w == x or (len(w) >= 4 and w in x) for x in qw))

        best = max(self._queries, key=score, default=None)
        if best is None or score(best) == 0:
            return ""
        return self._names.get(best, best)

    @staticmethod
    def _iou(a, b):  # a,b = (cx,cy,w,h) midpoint format
        ax1, ay1, ax2, ay2 = a[0]-a[2]/2, a[1]-a[3]/2, a[0]+a[2]/2, a[1]+a[3]/2
        bx1, by1, bx2, by2 = b[0]-b[2]/2, b[1]-b[3]/2, b[0]+b[2]/2, b[1]+b[3]/2
        iw = max(0.0, min(ax2, bx2) - max(ax1, bx1))
        ih = max(0.0, min(ay2, by2) - max(ay1, by1))
        inter = iw * ih
        union = a[2]*a[3] + b[2]*b[3] - inter
        return inter / union if union > 0 else 0.0

    def _nms(self, dets):  # class-agnostic, keep highest-confidence per region
        kept = []
        for d in sorted(dets, key=lambda x: x[1], reverse=True):
            if all(self._iou(d[2], k[2]) < self.NMS_IOU for k in kept):
                kept.append(d)
        return kept

    def _project_3d(self, cx, cy, box=None):
        """Box centre -> map point. With box=(w, h) the depth is the median of the valid pixels in the
        middle half of the box (one pixel can miss, e.g. on a clear bottle)."""
        if self._depth is None or self._info is None or self._rgb is None:
            return None
        try:
            depth_img = self.bridge.imgmsg_to_cv2(self._depth, "passthrough").astype(np.float32)
            if self._depth.encoding == "16UC1":   # real robot: millimetres
                depth_img = depth_img / 1000.0
        except Exception:
            return None
        h, w = depth_img.shape[:2]
        px = int(np.clip(cx, 0, w - 1))
        py = int(np.clip(cy, 0, h - 1))
        d = float(depth_img[py, px])
        if box is not None:
            bw, bh = max(2, int(box[0] / 4)), max(2, int(box[1] / 4))
            patch = depth_img[max(0, py - bh):min(h, py + bh + 1), max(0, px - bw):min(w, px + bw + 1)]
            valid = patch[np.isfinite(patch) & (patch > 0.0)]
            d = float(np.median(valid)) if valid.size else 0.0
        if d <= 0.0 or np.isnan(d):
            return None
        K = self._info.k
        fx, fy, cxp, cyp = K[0], K[4], K[2], K[5]
        cam_frame = self._rgb.header.frame_id
        ps = PointStamped()
        ps.header.frame_id = cam_frame
        ps.header.stamp = self._rgb.header.stamp
        ps.point.x = (px - cxp) * d / fx
        ps.point.y = (py - cyp) * d / fy
        ps.point.z = d
        try:
            tr = self._tf.lookup_transform(
                "map", cam_frame, self._rgb.header.stamp,
                timeout=ROS2Duration(seconds=0.5),
            )
        except Exception:
            try:
                tr = self._tf.lookup_transform(
                    "map", cam_frame, ROS2Time(seconds=0),
                    timeout=ROS2Duration(seconds=0.5),
                )
            except Exception:
                return None
        try:
            return do_transform_point(ps, tr).point
        except Exception:
            return None

    def _on_table_top(self, u, v):
        """No depth: where the camera ray through pixel (u, v) (the box's bottom middle) meets the
        table top height, in the map frame. None if there is no camera info or transform."""
        if self._info is None or self._rgb is None:
            return None
        K = self._info.k
        fx, fy, cxp, cyp = K[0], K[4], K[2], K[5]
        cam = self._rgb.header.frame_id
        tr = None
        for stamp in (self._rgb.header.stamp, ROS2Time(seconds=0)):
            try:
                tr = self._tf.lookup_transform("map", cam, stamp, timeout=ROS2Duration(seconds=0.5))
                break
            except Exception:
                continue
        if tr is None:
            return None

        def to_map(x, y, z):
            ps = PointStamped()
            ps.header.frame_id = cam
            ps.point.x, ps.point.y, ps.point.z = float(x), float(y), float(z)
            return do_transform_point(ps, tr).point

        try:
            p0, p1 = to_map(0.0, 0.0, 0.0), to_map((u - cxp) / fx, (v - cyp) / fy, 1.0)
        except Exception:
            return None
        top = table_area.table_height(self.node)
        if abs(p1.z - p0.z) < 1e-6:
            return None
        t = (top - p0.z) / (p1.z - p0.z)
        if t <= 0.0:
            return None
        return Point(x=p0.x + t * (p1.x - p0.x), y=p0.y + t * (p1.y - p0.y), z=top)

    # ── one more look (WaitForPickup) ──
    def detect_once(self, timeout=30.0):
        """Detect on the newest frame: no head move, no VLM, no 3D. Returns (frame, [(name, conf,
        (cx, cy, w, h))]) after the name dictionary and NMS, or (None, None) if unavailable."""
        frame = self._rgb
        if frame is None or not self._ovd.wait_for_service(timeout_sec=5.0):
            return None, None
        req = OpenVocabDetect.Request()
        req.image = frame
        req.queries = list(self._queries)
        req.box_threshold = float(self.BOX_THRESHOLD)
        req.text_threshold = float(self.TEXT_THRESHOLD)
        resp = self._wait_future(self._ovd.call_async(req), timeout=timeout)
        if resp is None:
            return None, None
        raw = [(d.name, float(d.confidence), (d.xywh[0], d.xywh[1], d.xywh[2], d.xywh[3]))
               for d in resp.detections if len(d.xywh) >= 4]
        cleaned = [(l, c, b) for l, c, b in ((self._clean_label(n), c, b) for n, c, b in raw) if l]
        return frame, [(n, c, b) for n, c, b, _ in self._keep(self._nms(cleaned), quiet=True)]

    def _keep(self, dets, quiet=False):
        """Only confident detections on the table (config: min_confidence, table.polygon).
        dets: [(name, conf, (cx, cy, w, h))] -> the kept ones, each with its map point (or None):
        [(name, conf, box, point)]."""
        low = table_area.min_confidence(self.node)
        poly = table_area.table_polygon(self.node)
        kept = []
        for name, conf, (cx, cy, w, h) in dets:
            if conf < low:
                if not quiet:
                    yasmin.YASMIN_LOG_INFO(f"   ignored {name} {conf:.2f}: below {low:.2f}")
                continue
            pt = self._project_3d(cx, cy, box=(w, h))
            if pt is None and poly is not None:   # clear/shiny things often have no depth reading
                pt = self._on_table_top(cx, cy + h / 2.0)
            if poly is not None and (pt is None or not table_area.inside(poly, pt.x, pt.y)):
                if not quiet:
                    where = "no depth" if pt is None else f"at ({pt.x:.2f}, {pt.y:.2f}), off the table"
                    yasmin.YASMIN_LOG_INFO(f"   ignored {name} {conf:.2f}: {where}")
                continue
            kept.append((name, conf, (cx, cy, w, h), pt))
        return kept

    # ── main ──
    def execute(self, blackboard):
        self._look_down()

        t0 = time.time()
        while (self._rgb is None or self._info is None) and time.time() - t0 < 5.0:
            time.sleep(0.1)
        if self._rgb is None or self._info is None:
            yasmin.YASMIN_LOG_ERROR("No camera image/info available.")
            return "failed"

        if not self._ovd.wait_for_service(timeout_sec=10.0):
            yasmin.YASMIN_LOG_ERROR("open_vocab/detect service not available.")
            return "failed"

        req = OpenVocabDetect.Request()
        req.image = self._rgb
        req.queries = list(self._queries)
        req.box_threshold = float(self.BOX_THRESHOLD)
        req.text_threshold = float(self.TEXT_THRESHOLD)
        yasmin.YASMIN_LOG_INFO(f"open_vocab queries: {self._queries}")

        resp = self._wait_future(self._ovd.call_async(req), timeout=120.0)
        if resp is None:
            yasmin.YASMIN_LOG_ERROR("open_vocab/detect failed or timed out.")
            return "failed"

        raw = [
            (d.name, float(d.confidence), (d.xywh[0], d.xywh[1], d.xywh[2], d.xywh[3]))
            for d in resp.detections
            if len(d.xywh) >= 4
        ]
        yasmin.YASMIN_LOG_INFO(f"Raw open-vocab detections ({len(raw)}):")
        for n, c, b in raw:
            yasmin.YASMIN_LOG_INFO(f"   {n}: {c:.2f} cxywh={b}")

        # boxes whose name matches no query ("", "##ng") are dropped
        cleaned = [(l, c, b) for l, c, b in ((self._clean_label(n), c, b) for n, c, b in raw) if l]
        kept = self._keep(self._nms(cleaned))   # confident + on the table, with map points
        try:   # already handled this run (taken away, or never picked up): not offered again
            done = set(blackboard["handled_names"] or [])
        except Exception:
            done = set()
        if done:
            kept = [k for k in kept if k[0] not in done]

        # VLM naming: convert the RGB once, then let the VLM name each kept crop.
        rgb_cv = None
        if self.VLM_ENABLE:
            try:
                rgb_cv = self.bridge.imgmsg_to_cv2(self._rgb, "bgr8")
            except Exception as e:
                yasmin.YASMIN_LOG_WARN(
                    f"VLM: cannot convert RGB ({e}); keeping DINO labels."
                )

        detected, doubted = [], []
        boxes = {}
        for name, conf, (cx, cy, w, h), pt in kept:
            ok = None
            if rgb_cv is not None:
                ok = verify_crop(
                    rgb_cv, (cx, cy, w, h), name,
                    model=self.VLM_MODEL, host=self.VLM_HOST, timeout=self.VLM_TIMEOUT,
                )
                yasmin.YASMIN_LOG_INFO(f"VLM: is it a {name}? {yes_no(ok)}")

            d3 = Detection3D()
            d3.name = name
            d3.confidence = float(conf)
            d3.xywh = [int(cx - w / 2), int(cy - h / 2), int(w), int(h)]
            if pt is not None:
                d3.point = pt
            (doubted if ok is False else detected).append(d3)
            boxes[id(d3)] = (cx, cy, w, h)

        # The VLM said "no": the robot deals with these objects last. Meanwhile, in the background,
        # the VLM picks a name for each from the list; the name changes only if it also confirms it.
        if doubted:
            yasmin.YASMIN_LOG_WARN(f"VLM doubts {[d.name for d in doubted]}: handling them last")
            cands = list(self._names.values()) or list(self._queries)
            threading.Thread(target=self._rename_doubted, daemon=True,
                             args=(rgb_cv, [(d, boxes[id(d)]) for d in doubted], cands)).start()
        detected += doubted
        blackboard["detected_objects"] = detected
        yasmin.YASMIN_LOG_INFO(
            f"Detected {len(detected)} object(s): "
            f"{[(d.name, round(d.confidence, 2)) for d in detected]}"
        )
        try:   # every detection drawn on the frame it was found on -> /referee_view
            referee_view.show(self.node, req.image, detected)
        except Exception as e:
            yasmin.YASMIN_LOG_WARN(f"referee view: {e}")
        if detected:
            self._found_before, self._empty = True, 0
        elif self._found_before:   # back at the table and nothing left?
            self._empty += 1
            if self._empty >= 2:   # looked twice: the table is clear
                yasmin.YASMIN_LOG_INFO("The table is clear: nothing left to sort.")
                return "succeeded"   # empty list -> SELECT_OBJECT -> FINISH
            yasmin.YASMIN_LOG_INFO("Nothing found; looking once more to be sure.")
        return "succeeded" if detected else "failed"