import rclpy
import DR_init

# 로봇 설정 상수
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA"

# 이동 속도 및 가속도
VELOCITY = 100
ACC = 100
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
    from DSR_ROBOT2 import posx,movej,movel,set_digital_output,wait, move_home  # 필요한 기능만 임포트
    # Release 동작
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


    pos1 = posx([540.898, 40, 200, 150, 179, 150])
    pos2 = posx([540.898, 40, 42.5, 150, 179, 150])
    pos3 = posx([214.555, -10.319, 150.5, 150, 179, 150])
    pos4 = posx([214.555, -10.319, 42.5, 150, 179, 150])
    JReady = [0, 0, 90, 0, 90, 0]
    movel(pos1, vel=VELOCITY, acc=ACC)
    release()
    wait(1)
	# 코드를 작성하시오.
    # pos1 = posx([500, 150, 200, 150, 179, 150])   
    movel(pos2, vel=VELOCITY, acc=ACC)
    grip()
    wait(1)

    movel(pos1, vel=VELOCITY, acc=ACC)
    movel(pos3, vel=VELOCITY, acc=ACC)
    movel(pos4, vel=VELOCITY, acc=ACC)
    release()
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