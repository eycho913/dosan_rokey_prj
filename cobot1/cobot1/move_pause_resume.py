import rclpy
import DR_init
import time

# 로봇 설정 상수
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

VELOCITY = 40
ACC = 60

# DR_init 설정
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


def initialize_robot():
    """로봇의 Tool과 TCP를 설정"""
    from DSR_ROBOT2 import set_tool, set_tcp,get_tool,get_tcp,ROBOT_MODE_MANUAL,ROBOT_MODE_AUTONOMOUS  # 필요한 기능만 임포트
    from DSR_ROBOT2 import get_robot_mode,set_robot_mode

    # Tool과 TCP 설정시 매뉴얼 모드로 변경해서 진행
    set_robot_mode(ROBOT_MODE_MANUAL)
    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)
    
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2)  # 설정 안정화를 위해 잠시 대기
    # 설정된 상수 출력
    print("#" * 50)
    print("Initializing robot with the following settings:")
    print(f"ROBOT_ID: {ROBOT_ID}")
    print(f"ROBOT_MODEL: {ROBOT_MODEL}")
    print(f"ROBOT_TCP: {get_tcp()}") 
    print(f"ROBOT_TOOL: {get_tool()}")
    print(f"ROBOT_MODE 0:수동, 1:자동 : {get_robot_mode()}")
    print(f"VELOCITY: {VELOCITY}")
    print(f"ACC: {ACC}")
    print("#" * 50)

def call_pause():
    """
    [핵심 기능] 로봇 이동 일시 정지 (Service Call)
    - 라이브러리 함수가 아닌 ROS 2 Service를 직접 호출하여 즉각적인 Pause를 요청합니다.
    """
    from dsr_msgs2.srv import MovePause
    
    # 서비스 클라이언트 생성: /{ROBOT_ID}/motion/move_pause 서비스 호출
    cli = DR_init.__dsr__node.create_client(MovePause, f'/{ROBOT_ID}/motion/move_pause')
    
    # 서비스 서버가 준비될 때까지 대기
    cli.wait_for_service()
    
    # 요청 전송 (비동기 호출) 및 완료 대기
    req = MovePause.Request()
    future = cli.call_async(req)
    rclpy.spin_until_future_complete(DR_init.__dsr__node, future)
    
    print(">>> 이동이 Pause 되었습니다.")

def call_resume():
    """
    [핵심 기능] 로봇 이동 재개 (Service Call)
    - Pause 된 로봇의 남은 모션을 재개합니다.
    """
    from dsr_msgs2.srv import MoveResume
    
    # 서비스 클라이언트 생성: /{ROBOT_ID}/motion/move_resume 서비스 호출
    cli = DR_init.__dsr__node.create_client(MoveResume, f'/{ROBOT_ID}/motion/move_resume')
    cli.wait_for_service()
    
    # 요청 전송 및 완료 대기
    req = MoveResume.Request()
    future = cli.call_async(req)
    rclpy.spin_until_future_complete(DR_init.__dsr__node, future)
    
    print(">>> 이동이 Resume 되었습니다.")


def perform_task():
    """
    [시나리오] 로봇 이동 -> 일시정지 -> 대기 -> 재개 -> 홈 복귀
    """
    print("Performing task...")

    from DSR_ROBOT2 import  posj,amovej,movej,get_current_posj
    import time


    print("로봇 MoveJ 시작합니다.")
    p1 = posj([-90, 0, 90, 0, 90, 0])
    print("목표 관절각도:", p1)
    # movej(p1, vel=20, acc=20) #동기 이동
    amovej(p1, vel=20, acc=20) #비동기 이동
    time.sleep(2)

    print("Pause 합니다.")
    call_pause()
    print("현재 관절각도:",get_current_posj())

    time.sleep(5)
    print("Resume 합니다.")
    call_resume()
    time.sleep(5)
    print("Resume 후 현재 관절각도:",get_current_posj())

    print("Home으로 이동합니다.")
    movej([0, 0, 90, 0, 90, 0], vel=20, acc=20)

def main(args=None):

    rclpy.init(args=args)

    # ★ 노드 생성 후 DR_init에 등록
    node = rclpy.create_node("move_pause_resume", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        initialize_robot()
        perform_task()

    except KeyboardInterrupt:
        print("\nNode interrupted by user. Shutting down...")
    except Exception as e:
        print(f"An unexpected error occurred: {e}")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
