# 테스트 코드
import rclpy
import DR_init
import time

# 로봇 설정 상수
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

# 이동 속도 및 가속도
VELOCITY = 60
ACC = 60

# 디지털 출력 상태
ON, OFF = 1, 0

# DR_init 설정
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

def initialize_robot():
    """로봇의 Tool과 TCP를 설정"""
    from DSR_ROBOT2 import set_tool, set_tcp, get_tool, get_tcp, ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS
    from DSR_ROBOT2 import get_robot_mode, set_robot_mode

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

def perform_task():
    """로봇이 수행할 작업"""
    print("Performing grip task...")
    from DSR_ROBOT2 import (
        set_digital_output,
        get_digital_input,
        movej, wait
    )

    # 🚨 추가된 기능: 1번~8번 핀의 디지털 입력 상태를 읽어서 예쁘게 출력합니다.
    def print_digital_inputs(action_name):
        print(f"\n▶ [{action_name}] 동작 완료 후 입력 신호 상태:")
        signals = []
        
        # print(get_digital_input(pin))
        for pin in range(1, 9): # 1번부터 8번 핀까지 검사
            val = get_digital_input(pin)
            signals.append(f"Pin{pin}: {val}")
        print(" | ".join(signals))
        print("-" * 50)

    # Release 동작
    def release():
        print("Releasing...")
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        set_digital_output(3, OFF)
        # set_digital_output(2, ON)
        # set_digital_output(1, OFF)
        wait(2.0) # 그리퍼가 완전히 열릴 때까지 충분히 대기
        # print_digital_inputs("Release")

    # Grip 동작 (기본)
    def grip():
        print("Gripping...")
        # set_digital_output(3, ON)
        # set_digital_output(2, OFF)
        set_digital_output(1, OFF)
        set_digital_output(2, OFF)
        set_digital_output(3, ON)
        wait(2.0)
        # print_digital_inputs("Grip 기본")

    def grip55():
        print("Gripping55")
        set_digital_output(1, OFF)
        set_digital_output(2, OFF)
        set_digital_output(3, ON)
        wait(2.0)
        # print_digital_inputs("Grip 55mm")

    def grip45():
        print("Gripping45")
        set_digital_output(1, ON)
        set_digital_output(2, ON)
        set_digital_output(3, OFF)
        # set_digital_output(2, ON)
        wait(2.0)
        # print_digital_inputs("Grip 45mm")

    def grip40():
        print("Gripping40")
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        set_digital_output(3, ON)
        wait(2.0)
        # print_digital_inputs("Grip 40mm")

    def grip2():
        print("Gripping2")
        set_digital_output(1, ON)
        set_digital_output(2, OFF)
        set_digital_output(3, ON)
        wait(2.0)
        # print_digital_inputs("Grip 2mm")

    # 초기 상태를 Release로 맞추고 신호 확인
    release()

    # Grip 및 Release 반복
    while rclpy.ok():
        release() # 다음 루프를 위해 다시 열어줍니다.
        grip55()  
        grip45()  
        grip40()  
        grip2()
        grip40()  
        grip45()  
        grip55()  
        release() # 다음 루프를 위해 다시 열어줍니다.

def main(args=None):
    """메인 함수: ROS2 노드 초기화 및 동작 수행"""
    rclpy.init(args=args)
    node = rclpy.create_node("grip_simple", namespace=ROBOT_ID)

    # DR_init에 노드 설정
    DR_init.__dsr__node = node

    # 초기화는 한 번만 수행
    initialize_robot()

    perform_task()
    
    rclpy.shutdown()

if __name__ == "__main__":
    main()