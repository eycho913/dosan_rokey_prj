#!/usr/bin/env python3

import rclpy
import DR_init
import time

from std_srvs.srv import Trigger
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

# ==============================
# 로봇 설정 상수
# ==============================
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

# 속도 / 가속도
VELOCITY = 80
ACC = 40

# 디지털 출력 상태
ON, OFF = 1, 0

# DR_init 설정
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# shaking motion 진폭
a_shake = [0, 0, 15, 10, 0, 0]

# 작업 중복 실행 방지용 전역 변수
is_busy = False


def initialize_robot():
    """로봇 초기 설정"""
    from DSR_ROBOT2 import (
        set_tool, set_tcp,
        get_tool, get_tcp,
        ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
        get_robot_mode, set_robot_mode
    )

    # 수동 모드 → Tool/TCP 설정
    set_robot_mode(ROBOT_MODE_MANUAL)
    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)

    # 자동 모드 전환
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2)

    # 설정 출력
    print("#" * 50)
    print("Initializing robot with the following settings:")
    print(f"ROBOT_ID: {ROBOT_ID}")
    print(f"ROBOT_MODEL: {ROBOT_MODEL}")
    print(f"ROBOT_TCP: {get_tcp()}")
    print(f"ROBOT_TOOL: {get_tool()}")
    print(f"ROBOT_MODE (0:수동, 1:자동): {get_robot_mode()}")
    print(f"VELOCITY: {VELOCITY}")
    print(f"ACC: {ACC}")
    print("#" * 50)


def perform_task():
    """밑간 작업 1회 수행"""
    print("Performing seasoning task...")

    from DSR_ROBOT2 import (
        posx,
        movej,
        movel,
        set_digital_output,
        wait,
        move_periodic
    )

    p_origin = [0, 0, 90, 0, 90, 0]
    p_shaking_ready_j = [-31.338, -10.978, 118.822, 42.208, 75.581, -1.099]

    # ==============================
    # Pepper Pick 위치
    # ==============================
    p_pp_pick = posx([829.956, -123.759, 222.507, 0.872, 88.103, -88.289])
    p_pp_pick_up = posx([829.956, -123.759, 350, 0.872, 88.103, -88.289])
    p_pp_pick_ready_j = [-19.319, 26.72, 114.72, -24.305, -55.399, -73.291]
    p_pp_pick_ready_up = posx([740.999, -123.879, 350, 0.81, 88.588, -88.001])

    # ==============================
    # Salt Pick 위치
    # ==============================
    p_st_pick = posx([838.268, -31.119, 224.833, 179.763, -93.315, 96.198])
    p_st_pick_up = posx([838.268, -31.119, 350, 179.763, -93.315, 96.198])
    p_st_pick_ready_j = [-5.065, 20.495, 116.011, -6.457, -43.056, -79.31]
    p_st_pick_ready_up = posx([743.303, -28.426, 350, 179.694, -93.609, 96.375])

    def release():
        print("Releasing...")
        set_digital_output(2, ON)
        set_digital_output(1, OFF)
        set_digital_output(3, OFF)

    def grip_pepper():
        print("Gripping...")
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        set_digital_output(3, ON)

    # ==========================================================
    # Pepper Process
    # ==========================================================
    print("=== Pepper Start Process ===")

    # 1. 원점 이동
    print("movej → origin")
    movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    release()

    # 2. Pepper Pick Ready 이동
    print("movej → pepper pick_ready")
    movej(p_pp_pick_ready_j, vel=VELOCITY, acc=ACC, r=20)

    # 3. Pepper Pick 이동
    print("movel → pepper pick")
    movel(p_pp_pick, vel=VELOCITY, acc=ACC)

    grip_pepper()
    wait(0.5)

    # 4. Pepper 잡고 올림
    print("movel → pepper pick_up")
    movel(p_pp_pick_up, vel=VELOCITY, acc=ACC, r=20)

    # 5. 원점 이동
    print("movej → origin")
    movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    # 6. Shaking Ready 이동
    print("movej → shaking_ready")
    movej(p_shaking_ready_j, vel=VELOCITY, acc=ACC)

    # 7. Shaking Motion
    print("move_periodic → pepper shaking")
    move_periodic(
        amp=a_shake,
        period=1,
        atime=0.8,
        repeat=3
    )

    # 8. 원점 복귀
    print("movej → origin")
    movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    # 9. Pepper Pick Ready 이동
    print("movej → pepper pick_ready")
    movej(p_pp_pick_ready_j, vel=VELOCITY, acc=ACC, r=20)

    # 10. Pepper Pick Ready Up 이동
    print("movel → pepper pick_ready_up")
    movel(p_pp_pick_ready_up, vel=VELOCITY, acc=ACC, r=20)

    # 11. Pepper Pick Up 이동
    print("movel → pepper pick_up")
    movel(p_pp_pick_up, vel=VELOCITY, acc=ACC, r=20)

    # 12. Pepper Pick 이동
    print("movel → pepper pick")
    movel(p_pp_pick, vel=VELOCITY, acc=ACC)

    release()
    wait(0.5)

    # 13. Pepper Pick Ready 이동
    print("movej → pepper pick_ready")
    movej(p_pp_pick_ready_j, vel=VELOCITY, acc=ACC, r=20)

    # 14. 원점 복귀
    print("movej → origin")
    movej(p_origin, vel=VELOCITY, acc=ACC)
    wait(1)

    print("=== Pepper Process Finished ===")

    # ==========================================================
    # Salt Process
    # ==========================================================
    print("=== Salt Start Process ===")

    # 1. 원점 이동
    print("movej → origin")
    movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    release()

    # 2. Salt Pick Ready 이동
    print("movej → salt pick_ready")
    movej(p_st_pick_ready_j, vel=VELOCITY, acc=ACC, r=20)

    # 3. Salt Pick 이동
    print("movel → salt pick")
    movel(p_st_pick, vel=VELOCITY, acc=ACC)

    grip_pepper()
    wait(0.5)

    # 4. Salt 잡고 올림
    print("movel → salt pick_up")
    movel(p_st_pick_up, vel=VELOCITY, acc=ACC, r=20)

    # 5. 원점 이동
    print("movej → origin")
    movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    # 6. Shaking Ready 이동
    print("movej → shaking_ready")
    movej(p_shaking_ready_j, vel=VELOCITY, acc=ACC)

    # 7. Shaking Motion
    print("move_periodic → salt shaking")
    move_periodic(
        amp=a_shake,
        period=1,
        atime=0.8,
        repeat=3
    )

    # 8. 원점 복귀
    print("movej → origin")
    movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    # 9. Salt Pick Ready 이동
    print("movej → salt pick_ready")
    movej(p_st_pick_ready_j, vel=VELOCITY, acc=ACC, r=20)

    # 10. Salt Pick Ready Up 이동
    print("movel → salt pick_ready_up")
    movel(p_st_pick_ready_up, vel=VELOCITY, acc=ACC, r=20)

    # 11. Salt Pick Up 이동
    print("movel → salt pick_up")
    movel(p_st_pick_up, vel=VELOCITY, acc=ACC, r=20)

    # 12. Salt Pick 이동
    print("movel → salt pick")
    movel(p_st_pick, vel=VELOCITY, acc=ACC)

    release()
    wait(0.5)

    # 13. Salt Pick Ready 이동
    print("movej → salt pick_ready")
    movej(p_st_pick_ready_j, vel=VELOCITY, acc=ACC, r=20)

    # 14. 원점 복귀
    print("movej → origin")
    movej(p_origin, vel=VELOCITY, acc=ACC)
    wait(1)

    print("=== Salt Process Finished ===")
    print("=== Seasoning Task Finished ===")

def seasoning_service_callback(request, response):
    """
    GUI / Flask / Bridge 쪽에서 서비스 요청을 보내면 실행되는 콜백.
    방식 A:
    - 서비스 요청 수신
    - perform_task() 전체 수행
    - 작업이 끝난 뒤 응답 반환
    """
    global is_busy

    print("[SERVICE] /dsr01/seasoning/start request received")

    if is_busy:
        response.success = False
        response.message = "밑간 작업이 이미 수행 중입니다."
        print("[SERVICE] Rejected: robot is busy")
        return response

    is_busy = True

    try:
        print("[SERVICE] Seasoning task started")
        perform_task()

        response.success = True
        response.message = "밑간 작업 완료"
        print("[SERVICE] Seasoning task completed")

    except Exception as e:
        response.success = False
        response.message = f"밑간 작업 실패: {e}"
        print(f"[SERVICE] Seasoning task failed: {e}")

    finally:
        is_busy = False

    return response


def main(args=None):
    rclpy.init(args=args)

    # namespace=dsr01
    node = rclpy.create_node("move_basic", namespace=ROBOT_ID)

    # DR_init 노드 연결
    DR_init.__dsr__node = node

    # 서비스 콜백과 내부 ROS 통신이 서로 막히지 않도록 ReentrantCallbackGroup 사용
    callback_group = ReentrantCallbackGroup()

    try:
        # 로봇 초기화는 노드 실행 시 1회만 수행
        initialize_robot()

        # 서비스 서버 생성
        # 최종 서비스 이름: /dsr01/seasoning/start
        service = node.create_service(
            Trigger,
            "seasoning/start",
            seasoning_service_callback,
            callback_group=callback_group
        )

        print("#" * 50)
        print("Seasoning service server is ready.")
        print("Service name: /dsr01/seasoning/start")
        print("Service type: std_srvs/srv/Trigger")
        print("Call example:")
        print('ros2 service call /dsr01/seasoning/start std_srvs/srv/Trigger "{}"')
        print("#" * 50)

        # 중요:
        # rclpy.spin(node) 대신 MultiThreadedExecutor 사용
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()

    except KeyboardInterrupt:
        print("\nInterrupted by user")

    except Exception as e:
        print(f"Error: {e}")

    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()