#!/usr/bin/env python3

import rclpy
import DR_init
import time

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
a_shake = [0, 0, 20, 0, 15, 0]


def initialize_robot():
    """로봇 초기 설정"""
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

    set_robot_mode(ROBOT_MODE_MANUAL)
    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)

    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2)

    print("#" * 50, flush=True)
    print("Initializing robot with the following settings:", flush=True)
    print(f"ROBOT_ID: {ROBOT_ID}", flush=True)
    print(f"ROBOT_MODEL: {ROBOT_MODEL}", flush=True)
    print(f"ROBOT_TCP: {get_tcp()}", flush=True)
    print(f"ROBOT_TOOL: {get_tool()}", flush=True)
    print(f"ROBOT_MODE (0:수동, 1:자동): {get_robot_mode()}", flush=True)
    print(f"VELOCITY: {VELOCITY}", flush=True)
    print(f"ACC: {ACC}", flush=True)
    print("#" * 50, flush=True)


def perform_task():
    """밑간 작업 1회 수행"""
    print("Performing seasoning task...", flush=True)

    from DSR_ROBOT2 import (
        posx,
        movej,
        movel,
        set_digital_output,
        wait,
        move_periodic
    )

    # ========================
    # 트레이 좌표
    # ========================
    p_t_origin = [0, 5, 85, 0, 90, 0]
    p_p_origin = [0, -10, 100, 0, 90, 0]

    p_tray_ready = posx([649.532, -5.771, 77.583, 19.484, 177.756, 21.65])
    p_tray_pick  = posx([652.783, -8.346, 33.137, 20.774, 177.922, 23.197])

    # 선반 동작
    p_tray_lift = posx([652.783, -8.346, 60, 20.774, 177.922, 23.197])
    p_tray_pull = posx([600, -8.346, 60, 20.774, 177.922, 23.197])
    p_tray_up   = posx([600, -8.346, 70, 20.774, 177.922, 23.197])

    # 🔥 원점에서 내려놓기
    p_place_down = posx([193.317, 23.735, 34.454, 47.065, 176.508, 47.77])   # 바닥 높이에 맞게 수정 필요

    p_origin = [0, 0, 90, 0, 90, 0]
    p_shaking_ready_j = [ 43.741, 17.664, 96.683, -58.8, 121.922, 37.679]

    # ==============================
    # Pepper Pick 위치
    # ==============================
    p_pp_pick = posx([     
    841.86,
    -122.187,
    217.646,
    174.986,
    -92.329,
    -90.381])
    # p_pp_pick_up = posx([ 847.817, -123.486, 306.725, 177.235, -92.275, -89.767])
    p_pp_pick_up = [
    -10.844,
    23.439,
    94.233,
    -9.729,
    -24.815,
    96.694]
    p_pp_pick_ready = [-10.234,-3.806, 106.115,-10.945, 16.545, 99.224]
    p_pp_pick_ready_up = posx([740.999, -123.879, 350, 0.81, 88.588, -88.001])

    # ==============================
    # Salt Pick 위치
    # ==============================
    p_st_pick = posx([
    849.818,
    -30.108,
    217.916,
    0.833,
    94.032,
    89.763])
    # p_st_pick_up = posx([ 854.009, -33.077, 307.12, 177.487, -94.323, -88.444])
    # p_st_pick_ready = posx([ 707.009, -33.077, 307.12, 177.487, -94.323, -88.444])
    p_st_pick_ready =[
    -4.987,
    20.883,
    96.843,
    -9.319,
    -34.027,
    96.692]
    p_st_pick_up = [-3.283, 23.903, 89.001, -5.951, -19.695, 95.364]


    def release():
        print("Releasing...", flush=True)
        set_digital_output(2, ON)
        set_digital_output(1, OFF)
        set_digital_output(3, OFF)
        wait(1.5)


    def grip_pepper():
        print("Gripping...", flush=True)
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        set_digital_output(3, ON)
        wait(1.5)

    # ========================
    # 그리퍼(트레이)
    # ========================
    def grip_tray():
        print("Gripper Close")
        set_digital_output(1, ON)
        set_digital_output(2, OFF)
        set_digital_output(3, ON)
        wait(1.5)

    # # ========================
    # # 트레이 시작
    # # ========================
    print("=== Tray Task Start ===")

    movej(p_t_origin, vel=VELOCITY, acc=ACC)
    release()

    # 접근
    movel(p_tray_ready, vel=VELOCITY, acc=ACC)

    # 내려가기
    movel(p_tray_pick, vel=70, acc=30)

    # 잡기
    grip_tray()

    # 살짝 들기
    movel(p_tray_lift, vel=70, acc=30)

    # 앞으로 빼기
    movel(p_tray_pull, vel=70, acc=40)

    # 위로
    movel(p_tray_up, vel=VELOCITY, acc=ACC)

    # print("Tilt wrist -13 deg") 
    # from DSR_ROBOT2 import get_current_posj 
    # current_j = get_current_posj()
    # tilt_j = current_j.copy() 
    # tilt_j[4] -= 13 # J5 축

    # movej(tilt_j, vel=VELOCITY, acc=ACC)

    # 🔥 원점으로 이동 (트레이 들고)
    movej(p_t_origin, vel=50, acc=25)

    # 🔥 아래로 내려가기 (핵심)
    movel(p_place_down, vel=30, acc=30)

    # 🔥 트레이 내려놓기
    release()

    # 🔥 로봇 초기좌표
    movej(p_t_origin, vel=VELOCITY, acc=ACC)
    
    # ==========================================================
    # Pepper Process
    # ==========================================================
    print("=== Pepper Start Process ===", flush=True)

    print("movej → origin", flush=True)
    movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    release()

    print("movel → pepper pick_ready", flush=True)
    movej(p_pp_pick_ready, vel=VELOCITY, acc=ACC, r=20)

    print("movel → pepper pick_up", flush=True)
    movej(p_pp_pick_up, vel=VELOCITY, acc=ACC, r=20)

    print("movej → pepper pick", flush=True)
    movel(p_pp_pick, vel=VELOCITY, acc=ACC)

    grip_pepper()
    # wait(0.5)

    print("movel → pepper pick_up", flush=True)
    movej(p_pp_pick_up, vel=VELOCITY, acc=ACC, r=20)

    print("movel → pepper pick_ready", flush=True)
    movej(p_pp_pick_ready, vel=VELOCITY, acc=ACC, r=20)

    print("movej → origin", flush=True)
    movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    print("movej → shaking_ready", flush=True)
    movej(p_shaking_ready_j, vel=VELOCITY, acc=ACC)

    print("move_periodic → pepper shaking", flush=True)

    # move_periodic(
    #     amp=a_shake,
    #     period=1,
    #     atime=0.8,
    #     repeat=2
    # )
    snap_amp = [0, 0, 20, 0, 15, 0]
    for i in range(3): # 3번 탁! 탁! 탁! 뿌리기
        print(f"{i}번")
        move_periodic(
            amp=snap_amp,
            period=1,    # 짧고 강렬한 속도
            atime=0.5,     # 즉각적인 가감속
            repeat=2,      # 1회만 흔들고 종료
            ref=0          # DR_BASE (글로벌 Z축 기준)
        )
        wait(0.5)          # 한 번 흔들고 0.2초 멈춤 (끊어치는 효과)

    print("movej → origin", flush=True)
    movej(p_p_origin, vel=VELOCITY, acc=ACC, r=20)

    # print("movej → pepper pick_ready", flush=True)
    # movej(p_pp_pick_ready_j, vel=VELOCITY, acc=ACC, r=20)

    # print("movel → pepper pick_ready_up", flush=True)
    # movel(p_pp_pick_ready_up, vel=VELOCITY, acc=ACC, r=20)

    print("movel → pepper pick_up", flush=True)
    movej(p_pp_pick_up, vel=VELOCITY, acc=ACC, r=20)

    print("movej → pepper pick", flush=True)
    movel(p_pp_pick, vel=VELOCITY, acc=ACC)

    release()
    # wait(0.5)

    print("movel → pepper pick_ready", flush=True)
    movej(p_pp_pick_up, vel=VELOCITY, acc=ACC, r=20)

    print("movel → pepper pick_ready", flush=True)
    movej(p_pp_pick_ready, vel=VELOCITY, acc=ACC, r=20)

    # print("movej → origin", flush=True)
    # movej(p_origin, vel=VELOCITY, acc=ACC, r=50)
    # wait(1)

    print("=== Pepper Process Finished ===", flush=True)

    # ==========================================================
    # Salt Process
    # ==========================================================
    print("=== Salt Start Process ===", flush=True)

    # print("movej → origin", flush=True)
    # movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    release()

    print("movel → salt pick_ready", flush=True)
    movej(p_st_pick_ready, vel=VELOCITY, acc=ACC, r=20)

    print("movel → salt pick_up", flush=True)
    movej(p_st_pick_up, vel=VELOCITY, acc=ACC, r=20)

    print("movel → salt pick", flush=True)
    movel(p_st_pick, vel=VELOCITY, acc=ACC)

    grip_pepper()
    wait(0.5)

    print("movel → salt pick_up", flush=True)
    movej(p_st_pick_up, vel=VELOCITY, acc=ACC, r=20)

    print("movel → salt pick_ready", flush=True)
    movej(p_st_pick_ready, vel=VELOCITY, acc=ACC, r=20)

    print("movej → origin", flush=True)
    movej(p_origin, vel=VELOCITY, acc=ACC, r=20)

    print("movej → shaking_ready", flush=True)
    movej(p_shaking_ready_j, vel=VELOCITY, acc=ACC)

    print("move_periodic → salt shaking", flush=True)
    # move_periodic(
    #     amp=a_shake,
    #     period=2,
    #     atime=0.8,
    #     repeat=2
    # )

    snap_amp = [0, 0, 20, 0, 15, 0]
    for i in range(3): # 3번 탁! 탁! 탁! 뿌리기
        print(f"{i}번")
        move_periodic(
            amp=snap_amp,
            period=1,    # 짧고 강렬한 속도
            atime=0.5,     # 즉각적인 가감속
            repeat=2,      # 1회만 흔들고 종료
            ref=0          # DR_BASE (글로벌 Z축 기준)
        )
        wait(0.5)          # 한 번 흔들고 0.2초 멈춤 (끊어치는 효과)


    print("movej → origin", flush=True)
    movej(p_p_origin, vel=VELOCITY, acc=ACC, r=20)

    # print("movej → salt pick_ready", flush=True)
    # movej(p_st_pick_ready_j, vel=VELOCITY, acc=ACC, r=20)

    print("movel → salt pick_ready_up", flush=True)
    movej(p_st_pick_ready, vel=VELOCITY, acc=ACC, r=20)

    print("movel → salt pick_up", flush=True)
    movej(p_st_pick_up, vel=VELOCITY, acc=ACC, r=20)

    print("movel → salt pick", flush=True)
    movel(p_st_pick, vel=VELOCITY, acc=ACC)

    release()
    wait(0.5)

    print("movel → salt pick_ready", flush=True)
    movej(p_st_pick_up, vel=VELOCITY, acc=ACC, r=20)

    print("movel → salt pick_ready_up", flush=True)
    movej(p_st_pick_ready, vel=VELOCITY, acc=ACC, r=20)

    print("movej → origin", flush=True)
    movej(p_origin, vel=VELOCITY, acc=ACC)
    wait(1)

    print("=== Salt Process Finished ===", flush=True)
    print("=== Seasoning Task Finished ===", flush=True)


def main(args=None):
    rclpy.init(args=args)

    node = rclpy.create_node("seasoning_task_once", namespace=ROBOT_ID)

    DR_init.__dsr__node = node

    try:
        initialize_robot()
        perform_task()

    except KeyboardInterrupt:
        print("\nInterrupted by user", flush=True)

    except Exception as e:
        print(f"Error: {e}", flush=True)

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()