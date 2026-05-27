##########################
"""
1. 단일 객체 인식 됬을 때 그 좌표로 이동
2. 복수 의 객체 인식 됬을 때 순서대로 좌표 이동 후 노드 종료
2.1 음성 추가
3. 전체 조사 기능 추가(
    - 전체 조사 기능>> 높은 좌표에서 각 나사 확인
    - 각 나사 번호 메기기 >> 좌표 통해 규칙 정해서 순서
4. 번호 받고 이동 기능
    - 번호를 yolo에서 할당으로 수정 >> 
    - 사용자가 번호 부르면 그 나사로 이동 조사 후 귀환
5. yolo에서 받는것이 아니라 DB에서 모든 나사 좌표와 번호를 가져옴 (Firebase 연동)
    _1 >> DB 연동 수정 
    _2 나사 조이는 기능 추가
    _3 나사 조이면서 토크값 확인
    _4 나사 조이는 성공!!!
"""
##########################

import os
import time
import sys
from scipy.spatial.transform import Rotation
import numpy as np
import rclpy
from rclpy.node import Node
import DR_init

# Firebase Admin SDK import
import firebase_admin
from firebase_admin import credentials
from firebase_admin import db

from common import settings
from common import db_paths
from common.firebase_client import get_db_reference

from od_msg.srv import SrvDepthPosition
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_share_directory
from robot_control.onrobot import RG

package_path = get_package_share_directory("robot_ppv")

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
VELOCITY, ACC = 60, 60
JHOME_POS = [0, 0, 90, 0, 90, 0]
GRIPPER_NAME = "rg2"
TOOLCHARGER_IP = "192.168.1.1"
TOOLCHARGER_PORT = "502"
DEPTH_OFFSET = -39.0
MIN_DEPTH = 2.0

ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


rclpy.init()
dsr_node = rclpy.create_node("robot_control_node", namespace=ROBOT_ID)
DR_init.__dsr__node = dsr_node

try:
    from DSR_ROBOT2 import movej, movel, get_current_posx, mwait, trans, posx
except ImportError as e:
    sys.exit()

gripper = RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT)


# ==========================================================
# 로봇 초기화
# ==========================================================

def initialize_robot():
    from DSR_ROBOT2 import (
        set_tool,
        set_tcp,
        get_tool,
        get_tcp,
        ROBOT_MODE_MANUAL,
        ROBOT_MODE_AUTONOMOUS,
        get_robot_mode,
        set_robot_mode
    )

    print("#" * 50, flush=True)
    print("[TENDERIZING_ONCE] Initializing robot", flush=True)
    print(f"ROBOT_ID: {ROBOT_ID}", flush=True)
    print(f"ROBOT_MODEL: {ROBOT_MODEL}", flush=True)
    print(f"ROBOT_TCP: {ROBOT_TCP}", flush=True)
    print(f"ROBOT_TOOL: {ROBOT_TOOL}", flush=True)
    print(f"VELOCITY: {VELOCITY}", flush=True)
    print(f"ACC: {ACC}", flush=True)
    print("#" * 50, flush=True)

    set_robot_mode(ROBOT_MODE_MANUAL)
    time.sleep(0.5)

    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)

    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2.0)

    print("#" * 50, flush=True)
    print("[TENDERIZING_ONCE] Robot initialized", flush=True)
    print(f"ROBOT_TCP: {get_tcp()}", flush=True)
    print(f"ROBOT_TOOL: {get_tool()}", flush=True)
    print(f"ROBOT_MODE: {get_robot_mode()}", flush=True)
    print("#" * 50, flush=True)


class RobotController(Node):
    def __init__(self):
        super().__init__("robot_integrated_controller")
        
        # 1. Firebase 초기화 설정
        self.init_firebase()
        
        self.init_robot()

        self.get_position_client = self.create_client(SrvDepthPosition, "/get_3d_position")
  
        while not self.get_position_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().info("Waiting for get_depth_position service...")

        self.get_keyword_client = self.create_client(Trigger, "/get_keyword")
        while not self.get_keyword_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().info("Waiting for get_keyword service...")
        self.get_keyword_request = Trigger.Request()
        
        # 번호별 위치 좌표를 기억하기 위한 딕셔너리 (DB에서 가져와 저장)
        self.saved_positions = {}

    def init_firebase(self):
        """공통 Firebase 설정을 사용해 Admin SDK를 초기화합니다."""
        try:
            get_db_reference("/")
            self.get_logger().info("Firebase 초기화 완료")
        except Exception as e:
            self.get_logger().error(f"Firebase 초기화 실패: {e}")

    def fetch_positions_from_db(self):
        """Firebase DB에서 최신 검사 capture의 불량 마커 좌표를 가져옵니다.
        session 구조를 우선 사용하고, 없으면 기존 flat captures 구조로 fallback합니다.
        """
        try:
            robot_state = get_db_reference(
                f"robots/{settings.ROBOT_ID}"
            ).get() or {}

            site_state = get_db_reference(
                f"sites/{settings.SITE_ID}"
            ).get() or {}

            latest_index = get_db_reference(
                f"indexes/{settings.SITE_ID}/latest"
            ).get() or {}

            capture_id = (
                latest_index.get("latest_capture_id")
                or robot_state.get("current_capture_id")
                or site_state.get("latest_capture_id")
            )

            if not capture_id:
                self.get_logger().warn("current_capture_id 또는 latest_capture_id가 없습니다.")
                return False

            lookup = get_db_reference(
                db_paths.index_capture_lookup_path(capture_id)
            ).get() or {}

            session_id = lookup.get("session_id")
            workstation_id = lookup.get("workstation_id")

            if not session_id or not workstation_id:
                if latest_index.get("latest_capture_id") == capture_id:
                    session_id = session_id or latest_index.get("latest_session_id")
                    workstation_id = workstation_id or latest_index.get("latest_workstation_id")

            if not session_id or not workstation_id:
                if robot_state.get("current_capture_id") == capture_id:
                    session_id = session_id or robot_state.get("current_session_id")
                    workstation_id = workstation_id or robot_state.get("current_workstation_id")

            markers = None
            marker_source = "none"
            session_marker_path = None
            flat_marker_path = db_paths.inspection_markers_path(capture_id)

            if session_id and workstation_id:
                session_marker_path = db_paths.session_markers_path(
                    session_id,
                    workstation_id,
                    capture_id,
                )
                markers = get_db_reference(session_marker_path).get()
                if markers:
                    marker_source = "session"

            if not markers:
                markers = get_db_reference(flat_marker_path).get()
                if markers:
                    marker_source = "flat_fallback"

            if not markers:
                self.get_logger().warn(
                    f"capture_id={capture_id}에서 markers 데이터를 찾을 수 없습니다. "
                    f"session_id={session_id}, workstation_id={workstation_id}"
                )
                return False

            self.saved_positions.clear()
            robot_posx = get_current_posx()[0]

            items = markers.items() if isinstance(markers, dict) else enumerate(markers)
            defect_count = 0

            for marker_id, data in items:
                if not data or "position" not in data:
                    continue

                status = data.get("status")
                action_state = data.get("action_state")

                if status not in ["defect", "failed"]:
                    continue

                if action_state in ["manual_checked", "robot_checked"]:
                    continue

                pos_data = data["position"]

                if isinstance(pos_data, dict):
                    x = float(pos_data.get("x", 0.0))
                    y = float(pos_data.get("y", 0.0))
                    z = float(pos_data.get("z", 0.0))
                    target_coords = [x, y, z, robot_posx[3], robot_posx[4], robot_posx[5]]
                elif isinstance(pos_data, (list, tuple)):
                    if len(pos_data) == 3:
                        target_coords = list(pos_data) + list(robot_posx[3:])
                    elif len(pos_data) == 6:
                        target_coords = list(pos_data)
                    else:
                        continue
                else:
                    continue

                str_marker_id = str(marker_id)
                self.saved_positions[str_marker_id] = target_coords
                defect_count += 1

                self.get_logger().info(
                    f"[DB 로드 완료] source={marker_source}, "
                    f"session_id={session_id}, workstation_id={workstation_id}, "
                    f"capture_id={capture_id}, marker={str_marker_id}, "
                    f"status={status}, target={target_coords[:3]}"
                )

                update_payload = {
                    "action_state": "robot_target_loaded",
                    "updated_at": int(__import__("time").time() * 1000)
                }

                if marker_source == "session" and session_marker_path:
                    get_db_reference(
                        f"{session_marker_path}/{str_marker_id}"
                    ).update(update_payload)

                    get_db_reference(
                        f"{flat_marker_path}/{str_marker_id}"
                    ).update(update_payload)

                elif marker_source == "flat_fallback":
                    get_db_reference(
                        f"{flat_marker_path}/{str_marker_id}"
                    ).update(update_payload)

            if defect_count == 0:
                self.get_logger().warn(
                    f"capture_id={capture_id}에서 로봇이 처리할 불량 나사가 없습니다."
                )
                return False

            self.get_logger().info(
                f"최신 검사 데이터 동기화 완료: "
                f"source={marker_source}, capture_id={capture_id}, 불량 대상 {defect_count}개"
            )
            return True

        except Exception as e:
            self.get_logger().error(f"DB 조회 실패: {e}")
            return False

    def get_robot_pose_matrix(self, x, y, z, rx, ry, rz):
        R = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x, y, z]
        return T

    def transform_to_base(self, camera_coords, gripper2cam_path, robot_pos):
        gripper2cam = np.load(gripper2cam_path)
        coord = np.append(np.array(camera_coords), 1)
        x, y, z, rx, ry, rz = robot_pos
        base2gripper = self.get_robot_pose_matrix(x, y, z, rx, ry, rz)
        base2cam = base2gripper @ gripper2cam
        td_coord = np.dot(base2cam, coord)
        return td_coord[:3]

    def robot_control(self):
        self.get_logger().info("음성 명령을 기다립니다... (대상을 말해주세요)")
        
        get_keyword_future = self.get_keyword_client.call_async(self.get_keyword_request)
        rclpy.spin_until_future_complete(self, get_keyword_future)
        
        result = get_keyword_future.result()

        if not result or not result.success or not result.message:
            self.get_logger().warn("음성 인식 실패 또는 빈 메시지. 다시 시도합니다.")
            return False

        target_obj = result.message.strip().replace("'", "").replace('"', "").lower()
        self.get_logger().info(f"명령: '{target_obj}'")
        
        # --- 1. 전체 조사(all_check) 기능: 좌표 수집 및 DB 가져오기 ---
        if target_obj == "all_check":
            self.get_logger().info("전체 조사(all_check) 모드 진입. 지정된 높은 좌표로 이동합니다.")
            all_check_pos = [-7.997, 24.168, 48.78, -0.063, 107.244, -7.838]
            movej(all_check_pos, vel=VELOCITY, acc=ACC)
            mwait()
            time.sleep(1.0) # 카메라 안정화를 위한 대기

            # Detection 노드에 동작을 요청하여 DB를 업데이트 하도록 유도 (기존 서비스 호출 유지)
            self.get_logger().info("Detection 노드에 검사 요청 중...")
            _ = self.get_target_list("all") 
            
            # DB가 업데이트 될 수 있도록 약간의 시간 지연 대기
            time.sleep(2.0)
            
            self.get_logger().info("작업 완료 확인. Firebase DB에서 나사 좌표 및 할당 번호를 조회합니다.")
            success = self.fetch_positions_from_db()
            
            if success:
                self.get_logger().info("DB 동기화 완료. 다음 명령을 대기하기 위해 홈으로 복귀합니다.")
            else:
                self.get_logger().warn("DB 동기화에 실패했습니다.")
                
            movej(JHOME_POS, vel=VELOCITY, acc=ACC)
            mwait()
            return True

        # --- 2. 개별 번호 호출 시 Firebase DB에 연동된 저장된 위치로 이동 ---
        # "1", "2" 와 같은 숫자 번호 또는 "pos1" 형태로 입력될 때 처리
        # 문자열에서 숫자 부분만 추출
        marker_key = "".join(filter(str.isdigit, target_obj))
        
        if marker_key in self.saved_positions:
            target_pos = self.saved_positions[marker_key]
            self.get_logger().info(f"DB에 할당된 번호 '{marker_key}' 좌표로 이동합니다.")
            self.touch_target(target_pos)
            
            self.get_logger().info("터치 완료. 홈(JHOME_POS) 위치로 복귀합니다.")
            movej(JHOME_POS, vel=VELOCITY, acc=ACC)
            mwait()
            return True

        # --- 3. 기존 일반 객체 탐색 ---
        else:
            if not marker_key and not target_obj.startswith("pos"):
                # "1" 같은 DB번호가 아닐 경우 일반 탐색 (생략 또는 기존 코드 유지)
                check_all_pos = [-7.997, 24.168, 48.78, -0.063, 107.244, -7.838]
                movel(check_all_pos, vel=VELOCITY, acc=ACC)
                mwait()
                
                target_pos_list = self.get_target_list(target_obj)
                
                if not target_pos_list:
                    self.get_logger().warn(f"[{target_obj}]의 좌표를 찾지 못했거나 DB 번호가 아닙니다.")
                    return False
                else:
                    self.get_logger().info(f"총 {len(target_pos_list)}개의 객체 발견. 작업을 시작합니다.")
                    for i, pos in enumerate(target_pos_list):
                        self.get_logger().info(f"--- {i+1}번째 객체 이동 중 ---")
                        self.touch_target(pos)
                    
                self.get_logger().info("모든 작업 완료. 홈(JHOME_POS) 위치로 복귀합니다.")
                movej(JHOME_POS, vel=VELOCITY, acc=ACC)
                mwait()
                return True
            else:
                self.get_logger().warn(f"'{target_obj}'(이)라는 번호로 DB에 할당된 좌표가 없습니다. 'all_check'를 먼저 실행했는지 확인하세요.")
                return False

    def get_target_list(self, target):
        """기존 Detection 서비스 호출 노드 로직"""
        new_request = SrvDepthPosition.Request()
        new_request.target = target
       
        future = self.get_position_client.call_async(new_request)
        rclpy.spin_until_future_complete(self, future)

        if future.result():
            result = future.result().depth_position.tolist()
            if not result or sum(result) == 0: return []

            path = os.path.join(package_path, "resource", "T_gripper2camera.npy")
            robot_posx = get_current_posx()[0]
            pos_list = []
            
            for i in range(0, len(result), 3):
                coord = result[i:i+3]
                if sum(coord) == 0: continue
                td = self.transform_to_base(coord, path, robot_posx)
                if td[2]:
                    td[2] = max(td[2] + DEPTH_OFFSET, MIN_DEPTH)
                    pos_list.append(list(td[:3]) + robot_posx[3:])
            return pos_list
        return []

    def init_robot(self):
        movej(JHOME_POS, vel=VELOCITY, acc=ACC)
        mwait()

    def touch_target(self, target_pos):
        target_pos_up = list(target_pos)
        target_pos_up[2] += 150.0

        self.get_logger().info(f"1. 상단 안전 높이({target_pos_up[2]:.1f}mm)로 이동 중...")
        movel(target_pos_up, vel=VELOCITY, acc=ACC)
        mwait()
        time.sleep(0.5) 

        self.get_logger().info(f"2. 타겟 정중앙({target_pos[2]:.1f}mm)으로 하강 (터치)...")
        movel(target_pos, vel=VELOCITY, acc=ACC)
        mwait()
        
        time.sleep(1.5)  

        self.get_logger().info("3. 안전 높이로 수직 상승 완료.")
        movel(target_pos_up, vel=VELOCITY, acc=ACC)
        mwait()
        time.sleep(0.5) 
        

def main(args=None):
    node = RobotController()
    try:
        initialize_robot()
        while rclpy.ok():
            node.robot_control()
            time.sleep(1.0) 
    except KeyboardInterrupt:
        node.get_logger().info("사용자에 의해 노드가 종료됩니다.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()