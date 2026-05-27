import rclpy
import DR_init

# 로봇 설정 상수
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

# 이동 속도 및 가속도
VELOCITY = 60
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
    from DSR_ROBOT2 import posx,movej,amovej,movej,movel,set_digital_output,get_digital_input,wait, move_periodic  # 필요한 기능만 임포트
    # Release 동작
    from DSR_ROBOT2 import (
        release_compliance_ctrl,release_force,
        check_force_condition,
        task_compliance_ctrl,
        set_desired_force,
        set_ref_coord,
        movej,
        movel,wait,
        DR_FC_MOD_REL,
        DR_AXIS_Z,
        DR_BASE,
        get_current_posx,
        posx
    )
    # def wait_digital_input(sig_num):
    #     while not get_digital_input(sig_num):
    #         wait(0.5)
    def release():
        print("Releasing...")
        set_digital_output(2, ON)
        set_digital_output(1, OFF)
        # wait_digital_input(2)

    # Grip 동작
    def grip():
        print("Gripping...")
        # release()
        set_digital_output(1, ON)
        set_digital_output(2, OFF)
        # wait_digital_input(1)
        
    def grip_peper():
        print("Gripping...")
        # release()
        set_digital_output(1, ON)
        set_digital_output(2, ON)
#====================================
# 좌표 설정
#====================================
    pos1 = posx([540.073, 183.242, 200, 150, 179, 150])
    pos2 = posx([540.073, 183.242, 65.932, 150, 179, 150])
    pos3 = posx([328.119, 12.487, 250.5, 150, 179, 150])
    pos4 = posx([328.119, 20.487, 165.5, 150, 179, 150])
    # pos4 = posx([328.119, 12.487, 160.5, 150, 179, 150])
    pos4_1 = posx([300.119, 40.487, 165.5, 41.12, 179, -46.552])

    pos_t =posx([    
    726.751,
    79.904,
    287.273,
    177.569,
    -93.134,
    90.085
    ])
    JReady = [0, 0, 90, 0, 90, 0]
    JReady2 = [0, -5, 95, 0, 90, 90]
    
    Jgrip2 = [ 
    10.903,
    32.132,
    115.192,
    14.817,
    -58.462,
    -99.374]
    Jgrip1 = [
    13.925,
    25.333,
    129.06,
    17.172,
    -65.657,
    -98.87]
    Jgrip3 = [     
    12.723,
    14.14,
    113.659,
    26.022,
    -37.488,
    -106.49]
    Jgrip4 =[
    9.8460,
    -17.412,
    128.317,
    2.8836,
    -4.2408,
    -90.2022
    ]
#====================================
# 좌표 설정
#====================================
    movej(JReady, vel=VELOCITY, acc=ACC)
    release()  # 그리퍼 열기
    wait(1)
    movej(Jgrip4, vel=VELOCITY, acc=ACC, r = 20)
    movej(Jgrip1, vel=VELOCITY, acc=ACC)
    movej(Jgrip2, vel=VELOCITY, acc=ACC)
    grip()    # 그리퍼 닫기
    wait(1)
    movel(pos_t, vel=VELOCITY, acc=ACC)
    # pos1 = posx([500, 150, 200, 150, 179, 150]) 
    #  
    # movej(Jgrip3, vel=VELOCITY, acc=ACC) 
    movej(Jgrip4, vel=VELOCITY, acc=ACC, r = 20)
    # movej(Jgrip4, vel=VELOCITY, acc=ACC)
    a0 = [10,70,0,0,0,10]
    a1 = [10,50,0,0,0,10]
    p0=  [1,2,0,0,0,10]
    p1 = [1,2,0,0,0,10]
    # a1 = [50,0,0,0,0,5]

#===========================================
# 연육 작업 (롤링)
#===========================================
    movej(JReady, vel=VELOCITY, acc=ACC, r = 50)
    movel(pos3, vel=VELOCITY, acc=ACC)
    movel(pos4, vel=VELOCITY, acc=ACC)
    # 힘 제어 시작
    print("힘 제어 시작...")
    current_pos = get_current_posx(DR_BASE)
    current_z = current_pos[0][2] # 튜플에서 Z축 좌표값 추출

    print(f"현재 높이: {current_z:.2f}")
    set_ref_coord(1) # Tool 좌표계 설정
    task_compliance_ctrl(stx=[1000, 1000, 700, 200, 200, 200])
    wait(0.5) # 안정화 대기(필수)
    set_desired_force(fd=[5, 5, 20, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
    while current_z > 150:
        move_periodic(amp= a0, period=2.0, atime=1.5, repeat=2)

        current_pos = get_current_posx(DR_BASE)
        current_z = current_pos[0][2] # 튜플에서 Z축 좌표값 추출
        print(f"현재 높이: {current_z:.2f}")

    print("힘 제어 해제...")
    release_force()
    release_compliance_ctrl()
#===========================================
#===========================================
# 연육 작업 (롤링)
#===========================================
    movej(JReady2, vel=VELOCITY, acc=ACC, r = 50)
    wait(1)
    # movel(pos3, vel=VELOCITY, acc=ACC)
    movel(pos4_1, vel=VELOCITY, acc=ACC)
    # 힘 제어 시작
    print("힘 제어 시작...")
    current_pos = get_current_posx(DR_BASE)
    current_z = current_pos[0][2] # 튜플에서 Z축 좌표값 추출

    print(f"현재 높이: {current_z:.2f}")
    set_ref_coord(1) # Tool 좌표계 설정
    task_compliance_ctrl(stx=[2000, 2000, 1000, 200, 200, 200])
    wait(0.5) # 안정화 대기(필수)
    set_desired_force(fd=[5, 5, 20, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
    while current_z > 150:
        # movel(pos3, vel=VELOCITY, acc=ACC)
        # movel(pos4, vel=VELOCITY, acc=ACC)
        # task_compliance_ctrl(stx=[1000, 1000, 200, 200, 200, 200])
        # wait(0.5) # 안정화 대기(필수)
        # set_desired_force(fd=[0, 0, 20, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
        move_periodic(amp= a1, period=2.0, atime=1.5, repeat=3)

        current_pos = get_current_posx(DR_BASE)
        current_z = current_pos[0][2] # 튜플에서 Z축 좌표값 추출
        print(f"현재 높이: {current_z:.2f}")

    print("힘 제어 해제...")
    release_force()
    release_compliance_ctrl()
#===========================================

    movej(JReady, vel=VELOCITY, acc=ACC, r = 30)
    # movel(pos3, vel=VELOCITY, acc=ACC, r = 20)
    # wait(2)

    movej(Jgrip4, vel=VELOCITY, acc=ACC, r = 20)

    movej(Jgrip3, vel=VELOCITY, acc=ACC)
    movej(Jgrip2, vel=VELOCITY, acc=ACC)
    wait(2)
    release()
    wait(1)
    movej(Jgrip1, vel=VELOCITY, acc=ACC, r = 20)
    movej(Jgrip4, vel=VELOCITY, acc=ACC, r = 20)
    movej(JReady, vel=VELOCITY, acc=ACC)
    # move_home()
    # set_digital_output([-1,2])
    pass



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