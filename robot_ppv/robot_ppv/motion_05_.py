"""
motion_05_.py
─────────────────────────────────────────────────────────────────────────────
motion_04__.py 에서 법선벡터(Normal Vector) 계산 로직을 제거하고,
아래 두 가지 기능만 남긴 버전입니다.

  1. 모션 제어 (Motion)
       - 안전 고도(SAFE_Z_LIMIT) 검사
       - movel 로 상단→타겟→상단 순서로 접근/이탈
       - movej 로 홈 복귀

  2. 스캔 노드 서비스 요청 (Scan Service Client)
       - /get_3d_position  (SrvDepthPosition) 으로 스캔 결과 수신
       - 좌표를 로봇 베이스 좌표계로 변환하여 반환
─────────────────────────────────────────────────────────────────────────────
"""

import os
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.node import Node
import DR_init

from od_msg.srv import SrvDepthPosition
from ament_index_python.packages import get_package_share_directory

# =================================================================
# [1] 로봇 및 안전 설정 상수
# =================================================================
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"

VELOCITY = 60
ACC      = 60

# 홈 조인트 위치
JHOME_POS = [0, 0, 90, 0, 90, 0]

# 타겟 접근 전 안전 상승 높이 (mm)
APPROACH_CLEARANCE = 150.0

# 💡 바닥 충돌 방지를 위한 최소 안전 고도 (mm)
SAFE_Z_LIMIT = 50.0

# 카메라 → 그리퍼 변환 행렬 파일명
GRIPPER2CAM_FILE = "T_gripper2camera.npy"

# 뎁스 오프셋 및 최소 뎁스
DEPTH_OFFSET = -39.0
MIN_DEPTH    = 2.0

# =================================================================
# [2] 두산 API 초기화 (전역)
# =================================================================
DR_init.__dsr__id    = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

rclpy.init()
dsr_node = rclpy.create_node("motion_05_node", namespace=ROBOT_ID)
DR_init.__dsr__node = dsr_node

try:
    from DSR_ROBOT2 import (
        movej, movel,
        get_current_posx,
        mwait,
        set_tool, set_tcp,
        get_tool, get_tcp,
        ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
        get_robot_mode, set_robot_mode,
    )
except ImportError as e:
    print(f"[ERROR] DSR_ROBOT2 import 실패: {e}")
    sys.exit(1)

package_path = get_package_share_directory("robot_ppv")


# =================================================================
# [3] 좌표 변환 보조 함수
# =================================================================
def _get_pose_matrix(x, y, z, rx, ry, rz) -> np.ndarray:
    """ZYZ 오일러 각도 → 4×4 동차변환행렬"""
    R = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3]  = [x, y, z]
    return T


def transform_to_base(camera_coords, gripper2cam_path: str, robot_pos) -> np.ndarray:
    """
    카메라 좌표계 → 로봇 베이스 좌표계 변환

    Parameters
    ----------
    camera_coords  : [cx, cy, cz]  카메라 좌표 (mm)
    gripper2cam_path : gripper2cam .npy 파일 경로
    robot_pos      : [x, y, z, rx, ry, rz]  현재 로봇 TCP 위치

    Returns
    -------
    np.ndarray  [bx, by, bz]  베이스 좌표 (mm)
    """
    gripper2cam = np.load(gripper2cam_path)
    coord = np.append(np.array(camera_coords, dtype=float), 1.0)
    x, y, z, rx, ry, rz = robot_pos
    base2gripper = _get_pose_matrix(x, y, z, rx, ry, rz)
    base2cam = base2gripper @ gripper2cam
    return np.dot(base2cam, coord)[:3]


# =================================================================
# [4] 메인 노드 클래스
# =================================================================
class MotionController(Node):
    """
    스캔 서비스로부터 3D 좌표를 받아 로봇을 이동시키는 노드.

    토픽/서비스
    -----------
    - 클라이언트: /get_3d_position  (SrvDepthPosition)
        요청(request) : target (str)  — 감지할 대상 레이블 또는 "all"
        응답(response): depth_position (float32[]) — 3개씩 묶인 좌표 배열
    """

    def __init__(self):
        super().__init__("motion_controller")

        # ── 스캔 서비스 클라이언트 ──────────────────────────────────
        self.scan_client = self.create_client(SrvDepthPosition, "/get_3d_position")
        self.get_logger().info("⏳ /get_3d_position 서비스 대기 중...")
        while not self.scan_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().info("  (서비스 미응답, 재시도...)")
        self.get_logger().info("✅ /get_3d_position 서비스 연결 완료!")

        # ── 변환행렬 파일 경로 ───────────────────────────────────────
        self.gripper2cam_path = os.path.join(
            package_path, "resource", GRIPPER2CAM_FILE
        )
        if not os.path.isfile(self.gripper2cam_path):
            self.get_logger().warn(
                f"⚠️  변환행렬 파일 없음: {self.gripper2cam_path}\n"
                "좌표 변환이 필요한 경우 파일을 배치하세요."
            )

    # ──────────────────────────────────────────────────────────────
    # 서비스 요청 (스캔)
    # ──────────────────────────────────────────────────────────────
    def request_scan(self, target: str = "all") -> list[list[float]]:
        """
        스캔 노드에 감지 요청을 보내고, 로봇 베이스 좌표 목록을 반환합니다.

        Parameters
        ----------
        target : 감지할 대상 레이블 (예: "screw", "bolt", "all")

        Returns
        -------
        list of [x, y, z, rx, ry, rz]  — 각 타겟의 로봇 베이스 좌표
        """
        self.get_logger().info(f"📡 스캔 요청 전송 → target='{target}'")

        req = SrvDepthPosition.Request()
        req.target = target

        future = self.scan_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        if not future.result():
            self.get_logger().error("❌ 스캔 서비스 응답 없음")
            return []

        raw = future.result().depth_position.tolist()
        if not raw or sum(raw) == 0:
            self.get_logger().warn("⚠️  스캔 결과 없음 (빈 응답)")
            return []

        # 현재 TCP 위치를 기준으로 베이스 좌표 변환
        robot_posx = get_current_posx()[0]
        pos_list   = []

        for i in range(0, len(raw), 3):
            coord = raw[i : i + 3]
            if sum(coord) == 0:
                continue

            if os.path.isfile(self.gripper2cam_path):
                td = transform_to_base(coord, self.gripper2cam_path, robot_posx)
                if td[2]:
                    td[2] = max(td[2] + DEPTH_OFFSET, MIN_DEPTH)
                base_pos = list(td[:3]) + list(robot_posx[3:])
            else:
                # 변환행렬이 없을 경우 카메라 좌표를 그대로 사용 (경고 발생 가능)
                self.get_logger().warn("변환행렬 없이 카메라 좌표를 직접 사용합니다.")
                base_pos = list(coord) + list(robot_posx[3:])

            pos_list.append(base_pos)
            self.get_logger().info(f"  → 좌표 수신: {[f'{v:.1f}' for v in base_pos[:3]]}")

        self.get_logger().info(f"✅ 총 {len(pos_list)}개 타겟 좌표 수신 완료")
        return pos_list

    # ──────────────────────────────────────────────────────────────
    # 모션 제어
    # ──────────────────────────────────────────────────────────────
    def go_home(self):
        """홈 위치(조인트)로 복귀"""
        self.get_logger().info("🏠 홈 위치로 복귀 중...")
        movej(JHOME_POS, vel=VELOCITY, acc=ACC)
        mwait()

    def visit_target(self, target_pos: list[float]):
        """
        단일 타겟으로 접근하고 복귀합니다 (수직 접근 패턴).

        흐름: 안전고도 체크 → 타겟 상단 이동 → 타겟 하강 → 타겟 상단 복귀

        Parameters
        ----------
        target_pos : [x, y, z, rx, ry, rz]  타겟 TCP 위치
        """
        x, y, z = target_pos[0], target_pos[1], target_pos[2]

        # ── 안전 고도 검사 ────────────────────────────────────────
        if z < SAFE_Z_LIMIT:
            self.get_logger().error(
                f"🚫 이동 취소: 목표 Z({z:.1f}mm) < 안전 고도({SAFE_Z_LIMIT}mm). "
                "바닥 충돌 위험!"
            )
            return

        # ── 접근 경유점 (타겟 바로 위) ───────────────────────────
        pos_up      = list(target_pos)
        pos_up[2]  += APPROACH_CLEARANCE

        self.get_logger().info(
            f"1️⃣  상단 안전 높이({pos_up[2]:.1f}mm)로 이동..."
        )
        movel(pos_up, vel=VELOCITY, acc=ACC)
        mwait()
        time.sleep(0.5)

        # ── 타겟 하강 ─────────────────────────────────────────────
        self.get_logger().info(
            f"2️⃣  타겟({z:.1f}mm)으로 하강..."
        )
        movel(target_pos, vel=VELOCITY, acc=ACC)
        mwait()
        time.sleep(1.0)

        # ── 수직 상승 복귀 ───────────────────────────────────────
        self.get_logger().info("3️⃣  상단 높이로 복귀 중...")
        movel(pos_up, vel=VELOCITY, acc=ACC)
        mwait()
        time.sleep(0.5)

    def run_scan_and_visit(self, target: str = "all"):
        """
        스캔 → 좌표 목록 수신 → 순차 방문 → 홈 복귀 를 수행하는 메인 시퀀스.

        Parameters
        ----------
        target : 스캔 노드에 전달할 감지 대상 레이블
        """
        # 1. 스캔 수행
        pos_list = self.request_scan(target)

        if not pos_list:
            self.get_logger().warn("탐색된 타겟이 없습니다. 홈으로 복귀합니다.")
            self.go_home()
            return

        # 2. 순차 방문
        self.get_logger().info(f"🔄 총 {len(pos_list)}개 타겟 순차 방문 시작")
        for idx, pos in enumerate(pos_list):
            self.get_logger().info(f"── [{idx + 1}/{len(pos_list)}] 타겟 이동 ──")
            self.visit_target(pos)

        # 3. 홈 복귀
        self.go_home()
        self.get_logger().info("🎉 모든 타겟 방문 완료!")


# =================================================================
# [5] 로봇 초기화 함수
# =================================================================
def initialize_robot(robot_tool: str = "Tool Weight", robot_tcp: str = "GripperDA_v1"):
    """로봇 모드 설정 및 툴/TCP 지정"""
    print("=" * 50)
    print(f"[motion_05_] 로봇 초기화: tool={robot_tool}, tcp={robot_tcp}")
    print("=" * 50)

    set_robot_mode(ROBOT_MODE_MANUAL)
    time.sleep(0.5)

    set_tool(robot_tool)
    set_tcp(robot_tcp)

    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2.0)

    print(f"  TCP : {get_tcp()}")
    print(f"  Tool: {get_tool()}")
    print(f"  Mode: {get_robot_mode()}")
    print("=" * 50)


# =================================================================
# [6] 메인 함수
# =================================================================
def main(args=None):
    node = MotionController()
    try:
        initialize_robot()

        # 홈 위치로 이동한 뒤 스캔 + 방문 시퀀스 실행
        node.go_home()
        node.run_scan_and_visit(target="all")

    except KeyboardInterrupt:
        node.get_logger().info("🛑 사용자에 의해 노드가 종료됩니다.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
