#!/usr/bin/env python3
#========================
"""
0. GUI 연동
1. 커스텀 interfaces로 각 동작마다 복구 동작 지정
    1. 각 모션에 조건 추가
"""
#========================
import signal
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
import DR_init

# 🚨 추가: 커스텀 서비스 임포트
from cobot_interfaces.srv import Recovery

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

RECOVERY_VEL = 20
RECOVERY_ACC = 20

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

stop_requested = False

class StopRequestedException(Exception):
    pass

def signal_handler(signum, frame):
    global stop_requested
    print(f"[RECOVERY_NODE] Signal received: {signum}", flush=True)
    stop_requested = True

def check_stop():
    if stop_requested:
        raise StopRequestedException("STOPPED_BY_USER")

def initialize_robot():
    from DSR_ROBOT2 import (
        set_tool, set_tcp,
        ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
        set_robot_mode
    )

    set_robot_mode(ROBOT_MODE_MANUAL)
    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)

    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2)

# ==========================================================
# 🚨 변경: 서비스를 받기 위해 Node 클래스로 감싸줍니다.
# ==========================================================
class RecoveryServiceNode(Node):
    def __init__(self):
        super().__init__("recovery_task_node", namespace=ROBOT_ID)

        # 🚨 추가: 외부에서 들어오는 파라미터를 받을 준비 (기본값은 'NONE')
        self.declare_parameter('failed_task', 'NONE')

        # Recovery 서비스 서버 생성
        self.srv = self.create_service(
            Recovery,
            "recovery/start", # namespace가 포함되므로 최종 경로는 /dsr01/recovery/start 가 됨
            self.recovery_callback
        )
        self.get_logger().info("Recovery Service is ready. Waiting for requests...")

    def recovery_callback(self, request, response):
        """중앙 컨트롤러에서 /dsr01/recovery/start 를 호출하면 실행됨"""
        failed_task = request.failed_task.upper()
        self.get_logger().info(f"[RECOVERY_NODE] Request received for task: {failed_task}")
        
        global stop_requested
        stop_requested = False  # 새로운 요청이 올 때마다 정지 플래그 초기화

        # 로봇이 움직이는 동안 ROS 통신이 먹통이 되지 않도록 스레드로 실행
        motion_thread = threading.Thread(target=self.perform_recovery_task, args=(failed_task,))
        motion_thread.start()
        motion_thread.join() # 로봇 동작이 끝날 때까지 대기 후 응답
        
        response.success = True
        response.message = f"{failed_task} recovery completed."
        return response

    def perform_recovery_task(self, failed_task):
        """기존 perform_recovery_task를 클래스 내부로 가져오고 조건문을 추가했습니다."""
        from DSR_ROBOT2 import movej, movel, wait

        try:
            check_stop()
            print(f"[RECOVERY_NODE] Starting specific motion for {failed_task}", flush=True)

            # ------------------------------------------------------
            # 🤖 조건별 모션 정의 구역 (여기에 movej, movel을 채우세요)
            # ------------------------------------------------------
            if failed_task == "TENDERIZING":
                print("[RECOVERY_NODE] Executing TENDERIZING recovery", flush=True)
                # 🚨 필수 추가: 제어에 필요한 디지털 입출력 함수 임포트
                from DSR_ROBOT2 import get_digital_input, set_digital_output

                # 센서가 연결된 디지털 입력 핀 번호 (하드웨어 배선에 맞게 수정 필요)
                # 예: 그리퍼 파지 센서가 1번에 연결되어 있다고 가정
                TOOL_SENSOR_PIN = 1                 
                # 현재 그리퍼가 툴을 잡고 있는지 확인 (True / False 반환)
                is_holding_tool = get_digital_input(TOOL_SENSOR_PIN)
                is_tray = get_digital_input(TOOL_SENSOR_PIN)
                if is_holding_tool:
                    TOOL_SENSOR_PIN = 2
                    if is_tray:
                        print(f"그리퍼 있음! Tray 로")
                        """
                        트레이 제자리로
                        """
                    else:
                        print(f"그리퍼 있음! Tool{failed_task} 로")
                        """
                        연육기 제자리로
                        """

                else:
                    print("그리퍼 없음! 바로 HOME으로")
                    movej([0, 0, 90, 0, 90, 0], vel=RECOVERY_VEL, acc=RECOVERY_ACC)
                    wait(1.0)

                
            elif failed_task == "SEASONING":
                print("[RECOVERY_NODE] Executing SEASONING recovery", flush=True)

                # 🚨 필수 추가: 제어에 필요한 디지털 입출력 함수 임포트
                from DSR_ROBOT2 import get_digital_input, set_digital_output

                # 센서가 연결된 디지털 입력 핀 번호 (하드웨어 배선에 맞게 수정 필요)
                # 예: 그리퍼 파지 센서가 1번에 연결되어 있다고 가정
                TOOL_SENSOR_PIN = 1 
                # 현재 그리퍼가 툴을 잡고 있는지 확인 (True / False 반환)
                is_holding_tool = get_digital_input(TOOL_SENSOR_PIN)
                is_tray = get_digital_input(TOOL_SENSOR_PIN)
                if is_holding_tool:
                    TOOL_SENSOR_PIN = 2
                    if is_tray:
                        print(f"그리퍼 있음! Tray 로")
                        """
                        트레이 제자리로
                        """
                    else:
                        print(f"그리퍼 있음! Tool{failed_task} 로")
                        """
                        소금 후추 제자리로
                        """

                else:
                    print("그리퍼 없음! 바로 HOME으로")
                    movej([0, 0, 90, 0, 90, 0], vel=RECOVERY_VEL, acc=RECOVERY_ACC)
                    wait(1.0)
                
                
            elif failed_task == "FRYING":
                print("[RECOVERY_NODE] Executing FRYING recovery", flush=True)

                # 🚨 필수 추가: 제어에 필요한 디지털 입출력 함수 임포트
                from DSR_ROBOT2 import get_digital_input, set_digital_output

                # 센서가 연결된 디지털 입력 핀 번호 (하드웨어 배선에 맞게 수정 필요)
                # 예: 그리퍼 파지 센서가 1번에 연결되어 있다고 가정
                TOOL_SENSOR_PIN = 1 
                # 현재 그리퍼가 툴을 잡고 있는지 확인 (True / False 반환)
                is_holding_tool = get_digital_input(TOOL_SENSOR_PIN)
                is_tray = get_digital_input(TOOL_SENSOR_PIN)
                if is_holding_tool:
                    TOOL_SENSOR_PIN = 2
                    if is_tray:
                        print(f"그리퍼 있음! Tray 로")
                        """
                        트레이 제자리로
                        """
                    else:
                        print(f"그리퍼 있음! Tool{failed_task} 로")
                        """
                        소금 후추 제자리로
                        """
                
            elif failed_task == "SAUCING":
                print("[RECOVERY_NODE] Executing SAUCING recovery", flush=True)

                # 🚨 필수 추가: 제어에 필요한 디지털 입출력 함수 임포트
                from DSR_ROBOT2 import get_digital_input, set_digital_output

                # 센서가 연결된 디지털 입력 핀 번호 (하드웨어 배선에 맞게 수정 필요)
                # 예: 그리퍼 파지 센서가 1번에 연결되어 있다고 가정
                TOOL_SENSOR_PIN = 1 
                # 현재 그리퍼가 툴을 잡고 있는지 확인 (True / False 반환)
                is_holding_tool = get_digital_input(TOOL_SENSOR_PIN)
                is_tray = get_digital_input(TOOL_SENSOR_PIN)
                if is_holding_tool:
                    TOOL_SENSOR_PIN = 2
                    if is_tray:
                        print(f"그리퍼 있음! Tray 로")
                        """
                        트레이 제자리로
                        """
                    else:
                        print(f"그리퍼 있음! Tool{failed_task} 로")
                        """
                        소스통 제자리로
                        """
                
            else:
                # ------------------------------------------------------
                # 기본 모션 (기존에 작성하셨던 코드 그대로 보존)
                # ------------------------------------------------------
                J_HOME = [0, 0, 90, 0, 90, 0]
                J_ROTATE_90 = [90, 0, 90, 0, 90, 0]

                print("[RECOVERY_NODE] Move to HOME", flush=True)
                check_stop()
                movej(J_HOME, vel=RECOVERY_VEL, acc=RECOVERY_ACC)
                check_stop()
                wait(0.5)
                check_stop()

                for i in range(2):
                    print(f"[RECOVERY_NODE] Recovery rotation cycle {i + 1}/2", flush=True)
                    movej(J_ROTATE_90, vel=RECOVERY_VEL, acc=RECOVERY_ACC)
                    check_stop()
                    wait(0.5)
                    check_stop()

                    movej(J_HOME, vel=RECOVERY_VEL, acc=RECOVERY_ACC)
                    check_stop()
                    wait(0.5)
                    check_stop()

            print("[RECOVERY_NODE] Recovery motion finished", flush=True)

        except StopRequestedException:
            print("[RECOVERY_NODE] Recovery task stopped by user", flush=True)
        except Exception as e:
            print(f"[RECOVERY_NODE] Recovery task failed: {e}", flush=True)


def main(args=None):
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    rclpy.init(args=args)

    # 1. 노드 생성
    node = RecoveryServiceNode()
    
    # 2. 기존 로직: DR_init에 현재 구동된 노드 연결
    DR_init.__dsr__node = node

    try:
        # 3. 로봇 모드, 툴, TCP 초기화
        initialize_robot()
        
        # 🚨 추가 및 변경: 파라미터 확인 및 단발성(One-Shot) 실행 로직
        initial_task = node.get_parameter('failed_task').value.upper()
        
        if initial_task != 'NONE':
            # all_task_service가 서브프로세스로 불렀을 때 (파라미터 있음)
            node.get_logger().warn(f"🚨 파라미터 감지됨: [{initial_task}] 단발성 복구 동작 실행!")
            node.perform_recovery_task(initial_task)
            
            # 모션이 끝나면 대기하지 않고 즉시 노드를 끄고 탈출해야 all_service가 완료를 감지함!
            node.get_logger().info("단발성 복구 완료. 프로세스를 종료합니다.")
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(0)
            
        else:
            # 단독으로 켜두었을 때 (파라미터 없음)
            node.get_logger().info("파라미터 없음. 서비스 대기 모드로 진입합니다.")
            executor = MultiThreadedExecutor()
            executor.add_node(node)
            executor.spin()

    except KeyboardInterrupt:
        print("[RECOVERY_NODE] KeyboardInterrupt received", flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0)

if __name__ == "__main__":
    main()