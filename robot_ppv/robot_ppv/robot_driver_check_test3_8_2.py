import os
import time
import sys
import traceback
from scipy.spatial.transform import Rotation
import numpy as np
import threading
import rclpy
from rclpy.node import Node
import DR_init

from od_msg.srv import SrvDepthPosition
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_share_directory
from robot_control.onrobot import RG

# 두산 로봇 설정 정보
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
VELOCITY, ACC = 60, 60
JHOME_POS = [0, 0, 90, 0, 90, 0]

# 그리퍼 및 툴체인저 설정
GRIPPER_NAME = "rg2"
TOOLCHARGER_IP = "192.168.1.1"
TOOLCHARGER_PORT = "502"

# [하드웨어 고정 좌표 설정]
TOOL_STATION_POS = [415.578, -245.516, 150.815, 37.934, -179.505, -51.596]   # 드라이버 거치 위치
TARGET_SCREW_POS = [511.0,  27.44, 66.25, 0.0, 180.0, 0.0]                      # 테스트용 기본 나사 위치
TARGET_SCREW_POS[2] += 100
# 토크 검수 임계값 (Nm)
TORQUE_THRESHOLD = 0.50

# ROS 2 및 두산 API 바인딩 전역 선언
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

rclpy.init()
dsr_node = rclpy.create_node("robot_screw_inspection_node", namespace=ROBOT_ID)
DR_init.__dsr__node = dsr_node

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


try:
    from DSR_ROBOT2 import (
        movej, movel, get_current_posx, mwait, trans, posx,
        task_compliance_ctrl, set_desired_force, release_compliance_ctrl, get_external_torque, get_current_posj, release_force,
        amovej, amovel, check_motion,
        drl_script_stop, DR_HOLD
    )
except ImportError as e:
    sys.exit(f"두산 로봇 API 임포트 실패: {e}")

# 전역 그리퍼 객체 초기화
gripper = RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT)


class RobotScrewInspector(Node):
    def __init__(self):
        super().__init__("robot_screw_inspector")
        
        # 로봇 초기 위치(홈)로 이동
        self.init_robot()
        
        # 비전 및 음성 캐시용 변수
        self.saved_positions = {"pos1": TARGET_SCREW_POS}  # 테스트용 기본 좌표 등록
        
        self.get_logger().info("=== 나사 체결 검수 시스템이 초기화되었습니다 ===")
        
        # [자동 실행 기능] 노드 실행 1초 후 자동으로 시퀀스 구동
        self.create_timer(1.0, self.auto_start_callback, callback_group=None)

    def init_robot(self):
        self.get_logger().info("로봇을 홈 위치로 이동합니다.")
        movej(JHOME_POS, vel=VELOCITY, acc=ACC)
        mwait()

    def auto_start_callback(self):
        self.get_logger().info("자동 테스트 스크립트를 시작합니다...")
        
        # 성공 여부 확인용 시퀀스 실행
        success = self.execute_screw_inspection_task(target_key="pos1")
        
        if success:
            self.get_logger().info("전체 검수 작업 시퀀스가 정상 종료되었습니다.")
        else:
            self.get_logger().error("검수 시퀀스 수행 중 오류가 발생했거나 불량이 감지되었습니다.")

    def execute_screw_inspection_task(self, target_key="pos1"):
        if target_key not in self.saved_positions:
            self.get_logger().error(f"지정된 번호 '{target_key}'의 나사 좌표가 캐시에 없습니다.")
            return False

        screw_pos = self.saved_positions[target_key]
        
        try:
            # [해결 1] 시작 전 홈 위치에서 그리퍼를 무조건 열어 충돌 방지
            self.get_logger().info("초기 안전 확보: 그리퍼를 개방합니다.")
            gripper.open_gripper()
            time.sleep(1.0)

            # --------------------------------------------------------
            # 1) 드라이버가 있는 위치로 이동
            # --------------------------------------------------------
            self.get_logger().info("Step 1) 드라이버 스테이션 상공으로 이동합니다.")
            tool_pos_up = list(TOOL_STATION_POS)
            tool_pos_up[2] += 100.0  
            
            movel(tool_pos_up, vel=VELOCITY, acc=ACC)
            mwait()
            
            # --------------------------------------------------------
            # 2) 드라이버 Pick
            # --------------------------------------------------------
            self.get_logger().info("Step 2) 하강하여 드라이버를 파지합니다.")
            movel(TOOL_STATION_POS, vel=VELOCITY, acc=ACC)
            mwait()
            
            gripper.close_gripper()  
            time.sleep(1.0)
            
            movel(tool_pos_up, vel=VELOCITY, acc=ACC)
            mwait()

            # --------------------------------------------------------
            # 3) 지정 번호 나사 위로 이동
            # --------------------------------------------------------
            self.get_logger().info(f"Step 3) 나사 위치({target_key}) 상공으로 이동합니다.")
            screw_pos_up = list(screw_pos)
            screw_pos_up[2] += 80.0  
            
            movel(screw_pos_up, vel=VELOCITY, acc=ACC)
            mwait()

            # --------------------------------------------------------
            # 4) 순응 제어 및 회전 진입 (보호 정지 에러 해결 로직)
            # --------------------------------------------------------
            self.get_logger().info("Step 4) 나사 표면을 향해 힘 감지 하강을 시작합니다.")
            
            # [수정] 지정 좌표로 무조건 이동하지 않고, 힘 감지 시 하강 중지
            self.get_logger().info("Step 4) 나사 표면까지 위치 제어로 먼저 하강합니다.")
            # [해결 2] 힘 제어를 켜기 '전에' 나사 접촉 위치까지 미리 이동!
            movel(screw_pos, vel=15, acc=15)
            mwait()
            time.sleep(0.5)
            
            # 비동기 명령 전달 후 실제 움직임이 시작될 때까지 짧게 대기
            time.sleep(0.5)
            
            contact_detected = False
            CONTACT_FORCE_LIMIT = 5.0 # Z축 접촉 임계값(N)
            
            # while check_motion() == 1:
            #     curr_force = get_tool_force()
            #     current_fz = abs(curr_force[2])
                
            #     if current_fz > CONTACT_FORCE_LIMIT:
            #         self.get_logger().info(f"접촉 완료! (Z축 힘: {current_fz:.2f} N). 하강을 중지합니다.")
            #         contact_detected = True
            #         # 로봇 정지: 현재 좌표로 다시 이동 명령을 내려 이전 하강 동작 취소
            #         curr_pos = get_current_posx()[0]
            #         amovel(curr_pos, vel=30, acc=30)
            #         mwait()
            #         break
                    
            #     time.sleep(0.05)
                
            # if not contact_detected:
            #     self.get_logger().warn("끝까지 하강했으나 접촉을 감지하지 못했습니다.")
            
            self.get_logger().info("순응 제어를 켜고 Z축 누르는 힘을 인가합니다.")
            task_compliance_ctrl(stx=[2000, 2000, 500, 200, 200, 200])
            # set_desired_force(fd=[0, 0, 10, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=0)
            time.sleep(0.5) # 힘이 안정적으로 적용될 여유 시간
            
            # self.get_logger().info("나사 홈 진입을 위한 미세 회전을 시작합니다.")
            # for angle in [10, -20, 10]:
            #     rot_pose = trans(get_current_posx()[0], [0, 0, 0, 0, 0, angle])
            #     movel(rot_pose, vel=10, acc=10)
            #     mwait()
            #     time.sleep(0.2)
            # release_force()
            release_compliance_ctrl()

            # --------------------------------------------------------
            # 5) 토크 감시 기반 나사 조임 루프 (robot_control_test_fin_9_2 방식)
            # --------------------------------------------------------
            self.get_logger().info("Step 5) 토크 감시 기반 나사 조임 루프를 시작합니다.")

            # ── 토크 임계값 설정 ──────────────────────────────────────────────
            # 음수 방향(조이기 방향) 토크만 체결 완료로 판단
            # 최소 절댓값 0.5 N·m 이상으로 고정
            J6_TORQUE_THRESHOLD = max(TORQUE_THRESHOLD, 0.5)
            MAX_TIGHTEN_DEG = 150.0   # 1사이클 최대 회전 각도 (도)
            TORQUE_POLL_SEC = 0.05    # 토크 감시 주기 (초)
            MAX_CYCLE = 10            # 최대 파지 반복 횟수

            self.get_logger().info(
                f"[토크검수] 임계값: -{J6_TORQUE_THRESHOLD:.3f} N·m | "
                f"최대 회전: {MAX_TIGHTEN_DEG}°/사이클 | 최대 {MAX_CYCLE}사이클"
            )

            is_normal = False
            self.max_torque = 0.0

            for cycle in range(MAX_CYCLE):
                # 회전 전 현재 TCP 위치 저장 (재삽입에 사용 — 회전 전 orientation 보존)
                insert_pos = list(get_current_posx()[0])

                # 현재 관절각 읽기 및 목표 관절각 설정
                curr_joint = get_current_posj()
                target_joint = list(curr_joint)
                initial_j6 = curr_joint[5]
                target_joint[5] = initial_j6 + MAX_TIGHTEN_DEG

                # 비동기 회전 시작 (저속 — 토크 감지 정확도 및 안전)
                self.get_logger().info(
                    f"[{cycle+1}/{MAX_CYCLE}] 비동기 조임 회전 시작 "
                    f"(J6: {initial_j6:.1f}° → {target_joint[5]:.1f}°, vel=10)"
                )
                amovej(target_joint, vel=10, acc=10)

                # J6 외력 토크 실시간 감시 (while True + drl_script_stop 즉시 정지)
                tightened_this_cycle = False
                cnt = 0  # 연속 임계 초과 카운터 (노이즈 오검지 방지)

                while True:
                    ext_torque = get_external_torque()

                    if ext_torque == -1 or not isinstance(ext_torque, list) or len(ext_torque) < 6:
                        self.get_logger().warn("[토크검수] 외력 토크 읽기 실패, 재시도...")
                        time.sleep(TORQUE_POLL_SEC)
                        continue

                    j6_torque = ext_torque[5]  # J6 축 외력 토크 [N·m]
                    motion_state = check_motion()  # 0: 정지, 1: 동작 중

                    abs_torque = abs(j6_torque)
                    if abs_torque > self.max_torque:
                        self.max_torque = abs_torque

                    print(
                        f"[{cycle+1}/{MAX_CYCLE}] J6 외력 토크: {j6_torque:+.4f} N·m "
                        f"(임계: -{J6_TORQUE_THRESHOLD:.3f} N·m | 최대: {self.max_torque:.4f} N·m)",
                        flush=True
                    )

                    # 음수 방향 토크(조이기 방향) 임계 도달 감지
                    if j6_torque <= -J6_TORQUE_THRESHOLD:
                        cnt += 1
                        if cnt >= 5:  # 연속 5회 이상 감지 시 체결 완료 확정
                            self.get_logger().info(
                                f"✅ 나사 체결 완료! "
                                f"J6 토크 {j6_torque:+.3f} N·m ≤ -{J6_TORQUE_THRESHOLD} N·m "
                                f"(연속 {cnt}회)"
                            )
                            drl_script_stop(DR_HOLD)  # 즉시 모션 중단
                            mwait()
                            tightened_this_cycle = True
                            is_normal = True
                            break
                    else:
                        cnt = 0  # 연속 카운터 리셋

                    # 최대 각도 도달 (토크 미달)
                    if motion_state == 0:
                        self.get_logger().info(
                            f"[{cycle+1}/{MAX_CYCLE}] 최대 각도 도달, 토크 미달 "
                            f"({j6_torque:+.3f} N·m > -{J6_TORQUE_THRESHOLD} N·m) → 다음 사이클"
                        )
                        break

                    time.sleep(TORQUE_POLL_SEC)

                if tightened_this_cycle:
                    self.get_logger().info("[토크검수] 체결 완료.")
                    break

                # 토크 미달: ① 들어올리기 → ② J6 복귀(공중) → ③ 재삽입 → 다음 사이클

                # ① 들어올리기 — 회전 후 현재 pose 기준 +30mm (orientation 유지 → 순수 Z 이동)
                self.get_logger().info(f"[{cycle+1}/{MAX_CYCLE}] ① 드라이버 들어올리기 (+30mm)")
                post_rot_pos = list(get_current_posx()[0])  # 회전 후 현재 TCP pose
                lift_pos = list(post_rot_pos)
                lift_pos[2] += 30.0
                movel(lift_pos, vel=20, acc=20)
                mwait()
                time.sleep(0.3)

                # ② J6 원위치 복귀 (-180°) — 공중에서 회전하므로 나사 마찰 없음
                self.get_logger().info(f"[{cycle+1}/{MAX_CYCLE}] ② J6 원위치 복귀 (공중 -180°)")
                curr_joint_after = get_current_posj()
                back_joint = list(curr_joint_after)
                back_joint[5] = initial_j6
                movej(back_joint, vel=60, acc=40)
                mwait()
                time.sleep(0.3)

                # ③ 드라이버 재삽입 — insert_pos(회전 전 orientation)로 하강하므로 J6 회전 없음
                self.get_logger().info(f"[{cycle+1}/{MAX_CYCLE}] ③ 드라이버 재삽입")
                movel(insert_pos, vel=10, acc=10)
                mwait()
                time.sleep(0.5)




            self.is_defective = not is_normal

            if self.is_defective:
                self.get_logger().error(
                    f"❌ 불량 판정! {MAX_CYCLE}사이클 후에도 목표 토크 미달. "
                    f"(최대 토크: {self.max_torque:.3f} N·m)"
                )
            else:
                self.get_logger().info(
                    f"✅ 정상 체결 완료 (최대 토크: {self.max_torque:.3f} N·m)"
                )

            # --------------------------------------------------------
            # 6) 복귀 시퀀스
            # --------------------------------------------------------
            self.get_logger().info("작업 완료. 드라이버를 원위치시킵니다.")
            movel(screw_pos_up, vel=VELOCITY, acc=ACC)
            mwait()
            
            movel(tool_pos_up, vel=VELOCITY, acc=ACC)
            mwait()
            movel(TOOL_STATION_POS, vel=VELOCITY, acc=ACC)
            mwait()
            
            gripper.open_gripper()
            time.sleep(1.0)
            
            movel(tool_pos_up, vel=VELOCITY, acc=ACC)
            mwait()
            self.init_robot()
            
            return is_normal

        except Exception as e:
            # [개선] 에러 발생 시 터미널에 상세 위치 추적(Traceback)을 출력하여 정확한 원인을 파악하게 함
            self.get_logger().error(f"예외 상황 발생으로 시퀀스 중단: {e}")
            self.get_logger().error(traceback.format_exc())
            release_compliance_ctrl() # 안전을 위해 힘 제어 무조건 강제 해제
            return False


def main(args=None):
    node = RobotScrewInspector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("사용자에 의해 시스템이 종료되었습니다.")
    finally:
        try:
            gripper.close_connection()
        except:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()