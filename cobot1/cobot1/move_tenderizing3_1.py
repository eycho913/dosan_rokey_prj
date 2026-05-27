import rclpy
import DR_init

# 로봇 설정 상수
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

# 이동 속도 및 가속도
VELOCITY = 50
ACC = 40
# 디지털 출력 상태
ON, OFF = 1, 0

# DR_init 설정
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


def initialize_robot():
    """로봇의 Tool과 TCP를 설정"""
    from DSR_ROBOT2 import set_tool, set_tcp  # 필요한 기능만 임포트

    # 설정된 상수 출력
    print("#" * 50)
    print("Initializing robot with the following settings:")
    print(f"ROBOT_ID: {ROBOT_ID}")
    print(f"ROBOT_MODEL: {ROBOT_MODEL}")
    print(f"ROBOT_TCP: {ROBOT_TCP}")
    print(f"ROBOT_TOOL: {ROBOT_TOOL}")
    print(f"VELOCITY: {VELOCITY}")
    print(f"ACC: {ACC}")
    print("#" * 50)

    # Tool과 TCP 설정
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
        set_digital_output(3, OFF)
        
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
    pos4 = posx([328.119, 60.487, 160.5, 150, 179, 150])
    pos4_2 = posx([328.119, 60.487, 155.0, 150, 179, 150])
    pos4_1 = posx([300.119, 60.487, 165.5, 41.12, 179, -46.552])

    pos_t = posx([726.751, 79.904, 287.273, 177.569, -93.134, 90.085])
    JReady = [0, 0, 90, 0, 90, 0]
    JReady2 = [0, -5, 95, 0, 90, 90]
    
    Jgrip1 = [13.925, 25.333, 129.06, 17.172, -65.657, -98.87]
    Jgrip2 = [10.903, 32.132, 115.192, 14.817, -58.462, -99.374]
    Jgrip3 = [12.723, 14.14, 113.659, 26.022, -37.488, -106.49]
    Jgrip4 = [9.8460, -17.412, 128.317, 2.8836, -4.2408, -90.2022]

    a0 = [10,60,0,0,0,5]
    a1 = [10,60,0,0,0,5]
    a2 = [30,30,40,0,0,0]
    
    p0 = [3,6,0,0,0,0]
    p1 = [3,6,0,0,0,0]
    p2 = [6,6,3,0,0,0]


    # ========================
    # 좌표 트레이
    # ========================
    p_origin = [0, 5, 85, 0, 90, 0]

    p_tray_ready = posx([649.532, -5.771, 77.583, 19.484, 177.756, 21.65])
    p_tray_pick  = posx([652.783, -8.346, 33.137, 20.774, 177.922, 23.197])
    # 🔥 원점에서 내려놓기
    p_place_down = posx([193.317, 23.735, 34.454, 47.065, 176.508, 47.77])   # 바닥 높이에 맞게 수정 필요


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
    movel(pos3, vel=VELOCITY, acc=ACC)
    movel(pos4_2, vel=VELOCITY, acc=ACC)


    print("힘 제어 시작...")
    set_ref_coord(1)
    task_compliance_ctrl(stx=[2500, 2500, 1000, 200, 200, 200])
    wait(0.5)
    # set_desired_force(fd=[5, 5, 5, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
    
    print("누르기 시작")
    # movel(pos4_2, vel=VELOCITY, acc=ACC)
    # wait(1)
    move_periodic(amp=a2, period=p2, atime=2, repeat=3)
    print("힘 제어 해제...")
    release_force()
    release_compliance_ctrl()

    # movej(JReady, vel=VELOCITY, acc=ACC, r=50)

    movel(pos4, vel=VELOCITY, acc=ACC)
    
    current_pos = get_current_posx(DR_BASE)
    current_z = current_pos[0][2]

    print("힘 제어 시작...")
    print(f"현재 높이: {current_z:.2f}")
    set_ref_coord(1)
    task_compliance_ctrl(stx=[2500, 2500, 800, 200, 200, 200])
    wait(0.5)
    set_desired_force(fd=[5, 5, 10, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
    # for i in [1,2,3]:
    #     movel(pos3, vel=VELOCITY, acc=ACC)
    #     movel(pos4, vel=VELOCITY, acc=ACC)    
    
    
    while current_z > 155:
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
    task_compliance_ctrl(stx=[2500, 2500, 800, 200, 200, 200])
    wait(0.5)
    set_desired_force(fd=[5, 5, 10, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
    
    while current_z > 155:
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
    movel(p_place_down, vel=30, acc=30)

    grip2()

    # 🔥 원점으로 이동 (트레이 들고)
    movej(p_origin, vel=50, acc=25)

    # 내려가기
    movel(p_tray_pick, vel=30, acc=30)

    release()

    # 접근
    movel(p_tray_ready, vel=VELOCITY, acc=ACC)

    # 🔥 원점 복귀
    movej(p_origin, vel=50, acc=25)

    print("=== Tray Task Finished ===")




def main(args=None):
    """메인 함수: ROS2 노드 초기화 및 동작 수행"""
    rclpy.init(args=args)
    node = rclpy.create_node("move_periodic", namespace=ROBOT_ID)

    # DR_init에 노드 설정
    DR_init.__dsr__node = node

    try:
        # 초기화는 한 번만 수행
        initialize_robot()

        # 작업 수행 (한 번만 호출)
        perform_task()

    except KeyboardInterrupt:
        print("\nNode interrupted by user. Shutting down...")
    except Exception as e:
        print(f"An unexpected error occurred: {e}")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()