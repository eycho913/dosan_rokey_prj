"""
screw_fine_detector.py
======================
grip_and_tighten 전에 로봇이 안전 위치(approach UP)로 이동한 뒤
이 노드에 '/screw_detect' Trigger 서비스를 요청하면:
  1. 현재 카메라 컬러 이미지에서 YOLO로 나사 bbox 검출
  2. 깊이 이미지 + CameraInfo 로 3D 카메라 좌표 계산
  3. TF 변환(camera_frame → base_frame) 으로 로봇 base 좌표 변환
  4. DB 좌표 대비 (dx, dy) 오프셋을 response.message 로 반환

response.message 형식:
  성공 : "dx=-5.23,dy=3.11"   (mm 단위, base frame XY 보정값)
  미검출: "SKIPPED"
  오류  : ""  + success=False

사용법 (robot_control_test_fin_6.py 에서):
  서비스 클라이언트로 '/screw_detect' Trigger 호출 →
  message 파싱 → target_pos[0] += dx, target_pos[1] += dy
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from cv_bridge import CvBridge
from scipy.spatial.transform import Rotation as R
from ultralytics import YOLO
import numpy as np
import os
import sys
import time
from pathlib import Path

# ── 경로 설정 ──────────────────────────────────────────────────────────────────
# 모델 파일: robot_ppv/resource/ 디렉토리에 위치
# ament_index 로 패키지 share 경로 탐색 (빌드 후 install 경로 자동 대응)
try:
    from ament_index_python.packages import get_package_share_directory
    _PKG_SHARE = get_package_share_directory('robot_ppv')
    _YOLO_MODEL_PATH = os.path.join(_PKG_SHARE, 'resource', 'hyupdong2_yolo11x_realtest_corrected_best.pt')
except Exception:
    # ament 환경 외부(직접 실행 등) 폴백: 소스 트리 기준 절대 경로
    _YOLO_MODEL_PATH = str(Path(__file__).resolve().parents[1] / 'resource' / 'hyupdong2_yolo11x_realtest_corrected_best.pt')

try:
    ROOT_DIR = Path(__file__).resolve().parents[2]
    if str(ROOT_DIR) not in sys.path:
        sys.path.insert(0, str(ROOT_DIR))
    from common import settings
    CAMERA_FRAME = settings.CAMERA_FRAME
    BASE_FRAME   = settings.BASE_FRAME
except Exception:
    # common 패키지가 없는 환경에서도 실행 가능하도록 기본값 설정
    CAMERA_FRAME = 'camera_color_optical_frame'
    BASE_FRAME   = 'base_0'


class ScrewFineDetectorNode(Node):
    """
    YOLO + RealSense Depth 로 나사의 base frame 좌표를 정밀 측정하여
    /screw_detect Trigger 서비스로 반환하는 노드.
    """

    def __init__(self):
        super().__init__('screw_fine_detector')

        # ── 파라미터 ────────────────────────────────────────────────────────────
        self.declare_parameter('yolo_model_path', _YOLO_MODEL_PATH)
        self.declare_parameter('camera_frame',    CAMERA_FRAME)
        self.declare_parameter('base_frame',      BASE_FRAME)
        self.declare_parameter('conf_threshold',  0.4)
        # 나사 중심부 깊이 샘플링 비율 (bbox의 몇 % 내를 중심으로 볼지)
        self.declare_parameter('depth_center_ratio', 0.2)

        model_path   = self.get_parameter('yolo_model_path').value
        self.cam_frame  = self.get_parameter('camera_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.conf_thresh = self.get_parameter('conf_threshold').value
        self.depth_center_ratio = self.get_parameter('depth_center_ratio').value

        # ── YOLO 모델 로딩 ──────────────────────────────────────────────────────
        if model_path and os.path.isfile(model_path):
            self.get_logger().info(f'[ScrewDetector] YOLO 모델 로딩: {model_path}')
            self.yolo = YOLO(model_path)
            self.get_logger().info('[ScrewDetector] ✅ YOLO 모델 로딩 완료')
        else:
            self.get_logger().error(
                f'[ScrewDetector] ❌ YOLO 모델 파일 없음: {model_path}\n'
                '→ 파라미터 yolo_model_path 를 올바르게 설정하세요.'
            )
            self.yolo = None

        # ── ROS 데이터 캐시 ─────────────────────────────────────────────────────
        self.bridge          = CvBridge()
        self.latest_img      = None   # bgr8 ndarray
        self.latest_depth    = None   # uint16 ndarray (mm)
        self.cam_info        = None   # CameraInfo

        # ── 센서 구독 ───────────────────────────────────────────────────────────
        self.create_subscription(
            Image, '/camera/camera/color/image_raw',
            self._img_cb, 1
        )
        self.create_subscription(
            Image, '/camera/camera/aligned_depth_to_color/image_raw',
            self._depth_cb, 1
        )
        self.create_subscription(
            CameraInfo, '/camera/camera/color/camera_info',
            self._info_cb, 1
        )

        # ── TF ─────────────────────────────────────────────────────────────────
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ── 서비스 서버 ─────────────────────────────────────────────────────────
        self.srv = self.create_service(Trigger, '/screw_detect', self._detect_cb)
        self.get_logger().info(
            '[ScrewDetector] ✅ /screw_detect 서비스 대기 중...\n'
            '  로봇이 안전 위치(approach UP)로 이동 후 서비스를 호출하면\n'
            '  YOLO로 나사 좌표를 측정하여 보정값(dx, dy)을 반환합니다.'
        )

    # ─────────────────────────────────── 콜백 ──────────────────────────────────
    def _img_cb(self, msg):
        try:
            self.latest_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'[ScrewDetector] 이미지 변환 오류: {e}')

    def _depth_cb(self, msg):
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().warn(f'[ScrewDetector] 깊이 이미지 변환 오류: {e}')

    def _info_cb(self, msg):
        self.cam_info = msg

    # ─────────────────────────────── TF 유틸 ───────────────────────────────────
    def _get_tf_matrix(self, target_frame: str, source_frame: str):
        """target_frame ← source_frame 변환 행렬 (4×4 ndarray) 반환. 실패 시 None."""
        try:
            t = self.tf_buffer.lookup_transform(
                target_frame, source_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            rot = R.from_quat([
                t.transform.rotation.x,
                t.transform.rotation.y,
                t.transform.rotation.z,
                t.transform.rotation.w,
            ]).as_matrix()
            mat = np.eye(4)
            mat[:3, :3] = rot
            mat[:3, 3]  = [
                t.transform.translation.x,
                t.transform.translation.y,
                t.transform.translation.z,
            ]
            return mat
        except Exception as e:
            self.get_logger().warn(f'[ScrewDetector] TF 변환 실패 ({source_frame}→{target_frame}): {e}')
            return None

    # ─────────────────────────── 서비스 핸들러 ─────────────────────────────────
    def _detect_cb(self, request, response):
        """
        /screw_detect Trigger 서비스 핸들러.

        성공 시 response.message = "dx={dx:.2f},dy={dy:.2f}"  (mm)
        미검출 시 response.message = "SKIPPED"
        오류 시 response.success = False
        """
        # ── 전제 조건 체크 ────────────────────────────────────────────────────
        if self.yolo is None:
            self.get_logger().error('[ScrewDetector] YOLO 모델 미로딩. 보정 불가.')
            response.success = False
            response.message  = 'YOLO_NOT_LOADED'
            return response

        if self.latest_img is None or self.latest_depth is None or self.cam_info is None:
            self.get_logger().warn('[ScrewDetector] 센서 데이터 미수신. 잠시 대기 후 재시도...')
            # 최대 3초 대기
            for _ in range(6):
                rclpy.spin_once(self, timeout_sec=0.5)
                if self.latest_img is not None and self.latest_depth is not None and self.cam_info is not None:
                    break
            if self.latest_img is None or self.latest_depth is None or self.cam_info is None:
                self.get_logger().error('[ScrewDetector] 센서 데이터 수신 실패.')
                response.success = False
                response.message  = 'NO_SENSOR_DATA'
                return response

        # ── YOLO 추론 ─────────────────────────────────────────────────────────
        img_bgr   = self.latest_img.copy()
        depth_img = self.latest_depth.copy()
        results   = self.yolo(img_bgr, verbose=False)[0]

        if len(results.boxes) == 0:
            self.get_logger().info('[ScrewDetector] YOLO 나사 미검출 → SKIPPED (기존 좌표 사용)')
            response.success = True
            response.message  = 'SKIPPED'
            return response

        # ── 신뢰도 가장 높은 나사 1개 선택 ──────────────────────────────────
        best_box  = None
        best_conf = -1.0
        for box in results.boxes:
            conf = float(box.conf[0].cpu().numpy()) if box.conf is not None else 0.0
            if conf > best_conf:
                best_conf = conf
                best_box  = box

        if best_conf < self.conf_thresh:
            self.get_logger().info(
                f'[ScrewDetector] 최고 신뢰도({best_conf:.2f}) < 임계({self.conf_thresh}) → SKIPPED'
            )
            response.success = True
            response.message  = 'SKIPPED'
            return response

        b = best_box.xyxy[0].cpu().numpy()
        xmin, ymin, xmax, ymax = b[0], b[1], b[2], b[3]
        cx_px = int((xmin + xmax) / 2)
        cy_px = int((ymin + ymax) / 2)
        bw    = xmax - xmin
        bh    = ymax - ymin
        self.get_logger().info(
            f'[ScrewDetector] YOLO 검출: conf={best_conf:.3f}, '
            f'bbox=[{int(xmin)},{int(ymin)},{int(xmax)},{int(ymax)}], '
            f'center=({cx_px},{cy_px})'
        )

        # ── 나사 중심 깊이 샘플링 ─────────────────────────────────────────────
        # bbox 중심 ratio 비율 영역의 유효 깊이 픽셀 최솟값(= 가장 가까운 점 = 나사 머리)
        h_img, w_img = depth_img.shape
        r = self.depth_center_ratio
        depth_samples = []
        for dy in range(int(-bh * r), int(bh * r) + 1):
            for dx in range(int(-bw * r), int(bw * r) + 1):
                nx = cx_px + dx
                ny = cy_px + dy
                if 0 <= nx < w_img and 0 <= ny < h_img:
                    z_mm = float(depth_img[ny, nx])
                    if 50.0 < z_mm < 1500.0:   # 5cm ~ 1.5m 유효 범위
                        depth_samples.append(z_mm)

        if not depth_samples:
            self.get_logger().warn('[ScrewDetector] 유효 깊이 없음 → SKIPPED')
            response.success = True
            response.message  = 'SKIPPED'
            return response

        # 나사 머리까지의 거리 = 유효 깊이 중 가장 작은 값(최솟값)
        cam_z_m = min(depth_samples) / 1000.0   # m 단위

        # ── 픽셀 → 카메라 3D 좌표 → base frame ───────────────────────────────
        fx = self.cam_info.k[0]
        fy = self.cam_info.k[4]
        cx = self.cam_info.k[2]
        cy = self.cam_info.k[5]

        cam_x_m = (cx_px - cx) * cam_z_m / fx
        cam_y_m = (cy_px - cy) * cam_z_m / fy

        tf_mat = self._get_tf_matrix(self.base_frame, self.cam_frame)
        if tf_mat is None:
            self.get_logger().warn('[ScrewDetector] TF 취득 실패 → SKIPPED')
            response.success = True
            response.message  = 'SKIPPED'
            return response

        pt_cam  = np.array([cam_x_m, cam_y_m, cam_z_m, 1.0])
        pt_base = tf_mat @ pt_cam   # base frame 좌표 (m 단위)

        # m → mm 변환
        detected_x_mm = pt_base[0] * 1000.0
        detected_y_mm = pt_base[1] * 1000.0
        detected_z_mm = pt_base[2] * 1000.0

        self.get_logger().info(
            f'[ScrewDetector] Base frame 나사 좌표: '
            f'X={detected_x_mm:.2f}mm, Y={detected_y_mm:.2f}mm, Z={detected_z_mm:.2f}mm'
        )

        # ── 응답 구성 ─────────────────────────────────────────────────────────
        # dx, dy는 로봇 컨트롤러가 파싱하여 target_pos에 더하는 보정값
        # 이 노드는 검출된 절대 좌표를 반환하고, 로봇 컨트롤러 측에서 DB 좌표와의 차이를 계산
        response.success = True
        response.message  = (
            f'x={detected_x_mm:.4f},'
            f'y={detected_y_mm:.4f},'
            f'z={detected_z_mm:.4f},'
            f'conf={best_conf:.4f}'
        )
        self.get_logger().info(
            f'[ScrewDetector] ✅ 반환: {response.message}'
        )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ScrewFineDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('[ScrewDetector] 노드 종료')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
