#=========================================
'''
0. 잘 안밀리는 문제 
1.1 접시 밀리는 문제 >> 접시 밑에 미끄럼 방지
1.2 고기가 롤러에 붙은 문제 >> z축으로 periodic을 부여
2. service 불러오면 신호 받아서 실행
2.1 고기가 밀려서 
3. 트레이 돌려놓기 코드 추가
3.1 연육 작업 힘 제어 수정
    .1.힘 N을 z축만 줌
    .2 힘제어(3.1 값)
    .3 힘제어 + 상하 스템프 추가
'''
#=========================================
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

# 이동 속도 및 가속도
VELOCITY = 50
ACC = 40
# 디지털 출력 상태
ON, OFF = 1, 0

# 작업 상태 플래그 (중복 실행 방지용)
is_busy = False  # 수정됨: is_working -> is_busy 로 이름 통일

# DR_init 설정
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


def initialize_robot():
    """로봇의 Tool과 TCP를 설정"""
    from DSR_ROBOT2 import set_tool, set_tcp, set_robot_mode, ROBOT_MODE_AUTONOMOUS

    print("#" * 50)
    print("Initializing robot with the following settings:")
    print(f"ROBOT_ID: {ROBOT_ID}")
    print(f"ROBOT_MODEL: {ROBOT_MODEL}")
    print(f"ROBOT_TCP: {ROBOT_TCP}")
    print(f"ROBOT_TOOL: {ROBOT_TOOL}")
    print(f"VELOCITY: {VELOCITY}")
    print(f"ACC: {ACC}")
    print("#" * 50)
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)

    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)


def perform_task():
    """기존 연육 동작 코드 (변경 없음)"""
    from DSR_ROBOT2 import posx, movej, movel, set_digital_output, wait, move_periodic
    from DSR_ROBOT2 import (
        release_compliance_ctrl, release_force,
        task_compliance_ctrl, set_desired_force, set_ref_coord,
        DR_FC_MOD_REL, DR_BASE, get_current_posx
    )

    def release():
        print("Releasing...")
        set_digital_output(2, ON)
        set_digital_output(1, OFF)
        set_digital_output(3, OFF)

    def grip():
        print("Gripping...")
        set_digital_output(1, ON)
        set_digital_output(2, OFF)
        
    def grip2():
        print("Gripper Close")
        set_digital_output(1, ON)
        set_digital_output(2, OFF)
        set_digital_output(3, ON)
        wait(1.5)

        
    #====================================
    # 좌표 설정
    #====================================
    pos3 = posx([328.119, 12.487, 250.5, 150, 179, 150])
    pos4 = posx([338.119, 10.487, 165.5, 150, 179, 150])
    pos4_1 = posx([320.119, 40.487, 160.5, 41.12, 179, -46.552])
    pos4_2 = posx([328.119, 0.487, 200, 150, 179, 150])

    pos_t = posx([726.751, 79.904, 287.273, 177.569, -93.134, 90.085])
    JReady = [0, 0, 90, 0, 90, 0]
    JReady2 = [0, -5, 95, 0, 90, 90]
    
    Jgrip1 = [13.925, 25.333, 129.06, 17.172, -65.657, -98.87]
    Jgrip2 = [10.903, 32.132, 115.192, 14.817, -58.462, -99.374]
    Jgrip3 = [12.723, 14.14, 113.659, 26.022, -37.488, -106.49]
    Jgrip4 = [9.8460, -17.412, 128.317, 2.8836, -4.2408, -90.2022]

    a0 = [10,60,0,0,0,3]
    a1 = [10,50,0,0,0,3]
    
    p0 = [3,6,0,0,0,0]
    p1 = [3,6,0,0,0,0]


    # ========================
    # 좌표 트레이
    # ========================
    p_origin = [0, 5, 85, 0, 90, 0]

    p_tray_ready = posx([649.532, -5.771, 77.583, 19.484, 177.756, 21.65])
    p_tray_pick  = posx([652.783, -8.346, 33.137, 20.774, 177.922, 23.197])
    # 🔥 원점에서 내려놓기
    p_place_down = posx([193.317, 03.735, 34.454, 47.065, 176.508, 47.77])   # 바닥 높이에 맞게 수정 필요


    #===========================================
    # 연육 작업 1 (롤링)
    #===========================================

    movej(JReady, vel=VELOCITY, acc=ACC)
    release()  
    wait(1)
    movej(Jgrip4, vel=VELOCITY, acc=ACC, r=20)
    movej(Jgrip1, vel=VELOCITY, acc=ACC)
    movej(Jgrip2, vel=VELOCITY, acc=ACC)
    grip()    
    wait(1)
    movel(pos_t, vel=VELOCITY, acc=ACC)
    
    movej(Jgrip4, vel=VELOCITY, acc=ACC, r=20)
    movej(JReady, vel=VELOCITY, acc=ACC, r=70)
    # movel(pos3, vel=VELOCITY, acc=ACC)
    # movel(pos4, vel=VELOCITY, acc=ACC)
    
    print("힘 제어 시작...")
    current_pos = get_current_posx(DR_BASE)
    current_z = current_pos[0][2]

    print(f"현재 높이: {current_z:.2f}")
    # set_ref_coord(1)
    # task_compliance_ctrl(stx=[3000, 3000, 1500, 200, 200, 200])
    # wait(0.5)
    # set_desired_force(fd=[0, 0, 10, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
    # for i in [1,2,3]:
    #     movel(pos3, vel=VELOCITY, acc=ACC)
    #     movel(pos4, vel=VELOCITY, acc=ACC)    
    
    
    while current_z > 160:
        movel(pos3, vel=VELOCITY, acc=ACC,r=50)
        movel(pos4, vel=VELOCITY, acc=ACC)

        set_ref_coord(1)
        task_compliance_ctrl(stx=[3000, 3000, 1500, 200, 200, 200])
        wait(0.5)
        set_desired_force(fd=[0, 0, 10, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
        # for i in [1,2,3]:
        
        move_periodic(amp=a0, period=p0, atime=2, repeat=2)
        current_pos = get_current_posx(DR_BASE)
        current_z = current_pos[0][2]
        print(f"현재 높이: {current_z:.2f}")

        print("힘 제어 해제...")
        release_force()
        release_compliance_ctrl()

    # #===========================================
    # # 연육 작업 2 (롤링)
    # #===========================================
    movej(JReady2, vel=VELOCITY, acc=ACC, r=50)
    wait(1)
    movel(pos4_1, vel=VELOCITY, acc=ACC)
    
    print("힘 제어 시작...")
    current_pos = get_current_posx(DR_BASE)
    current_z = current_pos[0][2]

    print(f"현재 높이: {current_z:.2f}")
    set_ref_coord(1)
    task_compliance_ctrl(stx=[3000, 3000, 1500, 200, 200, 200])
    wait(0.5)
    set_desired_force(fd=[0, 0, 10, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
    
    while current_z > 160:
        move_periodic(amp=a1, period=p1, atime=2, repeat=2)
        current_pos = get_current_posx(DR_BASE)
        current_z = current_pos[0][2]
        print(f"현재 높이: {current_z:.2f}")

    print("힘 제어 해제...")
    release_force()
    release_compliance_ctrl()
    # 🔥 중요: 다음 작업을 위해 좌표계를 다시 Base(0)로 초기화합니다.
    from DSR_ROBOT2 import set_ref_coord, DR_BASE
    set_ref_coord(DR_BASE) 
    wait(0.5)
    # #===========================================

    movej(JReady, vel=VELOCITY, acc=ACC, r=30)
    movej(Jgrip4, vel=VELOCITY, acc=ACC, r=20)
    movej(Jgrip3, vel=VELOCITY, acc=ACC)
    movej(Jgrip2, vel=VELOCITY, acc=ACC)
    wait(2)
    release()
    wait(1)
    movej(Jgrip1, vel=VELOCITY, acc=ACC, r=20)
    movej(Jgrip4, vel=VELOCITY, acc=ACC, r=20)
    movej(JReady, vel=VELOCITY, acc=ACC)

    #========================================
    # 트레이 복원 시작
    #========================================
    wait(2)
    print("=== Tray Back Task Start! ===")
    set_ref_coord(DR_BASE)
    movej(JReady, vel=VELOCITY, acc=ACC)

    wait(3)
    # 🔥 아래로 내려가기
    movel(p_place_down, vel=50, acc=40)

    grip2()

    # 🔥 원점으로 이동 (트레이 들고)
    movej(p_origin, vel=50, acc=25)

    # 내려가기
    movel(p_tray_pick, vel=40, acc=30)

    release()

    # 접근
    movel(p_tray_ready, vel=VELOCITY, acc=ACC)

    # 🔥 원점 복귀
    movej(p_origin, vel=50, acc=25)
    movej(JReady, vel=50, acc=25)

    print("=== Tray Task Finished ===")


def tenderizing_callback(request, response):
    """
    GUI / Flask / Bridge 쪽에서 서비스 요청을 보내면 실행되는 콜백.
    """
    global is_busy

    print("[SERVICE] /dsr01/tenderizing/start request received")

    if is_busy:
        response.success = False
        response.message = "연육 작업이 이미 수행 중입니다."  # 텍스트 수정
        print("[SERVICE] Rejected: robot is busy")
        return response

    is_busy = True

    try:
        print("[SERVICE] Tenderizing task started")
        perform_task()

        response.success = True
        response.message = "연육 작업 완료"  # 텍스트 수정
        print("[SERVICE] Tenderizing task completed")

    except Exception as e:
        response.success = False
        response.message = f"연육 작업 실패: {e}"  # 텍스트 수정
        print(f"[SERVICE] Tenderizing task failed: {e}")

    finally:
        is_busy = False

    return response


def main(args=None):
    """메인 함수"""
    rclpy.init(args=args)
    node = rclpy.create_node("move_periodic", namespace=ROBOT_ID)

    # DR_init에 노드 설정
    DR_init.__dsr__node = node

    callback_group = ReentrantCallbackGroup()

    try:
        initialize_robot()

        # 서비스 서버 생성
        service = node.create_service(
            Trigger,
            "tenderizing/start",
            tenderizing_callback,
            callback_group=callback_group
        )

        print("#" * 50)
        print("Tenderizing service server is ready.")  # 텍스트 수정
        print("Service name: /dsr01/tenderizing/start")
        print("Service type: std_srvs/srv/Trigger")
        print("Call example:")
        print('ros2 service call /dsr01/tenderizing/start std_srvs/srv/Trigger "{}"')
        print("#" * 50)
        
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()           

    except KeyboardInterrupt:
        print("\nNode interrupted by user. Shutting down...")

    except Exception as e:
        print(f"An unexpected error occurred: {e}")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()