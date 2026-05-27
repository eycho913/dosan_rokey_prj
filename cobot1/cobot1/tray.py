import rclpy
import DR_init
import time

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"

VELOCITY = 80
ACC = 40

ON, OFF = 1, 0

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


def initialize_robot():
    from DSR_ROBOT2 import set_tool, set_tcp, set_robot_mode
    from DSR_ROBOT2 import ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS

    set_robot_mode(ROBOT_MODE_MANUAL)
    set_tool("Tool Weight")
    set_tcp("GripperDA_v1")

    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(1)


def perform_task():
    from DSR_ROBOT2 import (
        movej, movel, posx,
        set_digital_output, wait
    )

    # ========================
    # ì¢Œí‘œ ì •ì˜
    # ========================

    p_origin = [0, 0, 90, 0, 90, 0]

    # íŠ¸ë ˆì´ ìœ„ ëŒ€ê¸° ìœ„ì¹˜
    p_tray_ready = posx([649.532, -5.771, 77.583, 19.484, 177.756, 21.65])

    # íŠ¸ë ˆì´ ìž¡ëŠ” ìœ„ì¹˜
    p_tray_pick = posx([652.783, -8.346, 33.137, 20.774, 177.922, 23.197])

    # ìž¡ê³  ì˜¬ë¼ì˜¨ ìœ„ì¹˜
    p_tray_up = posx([652.783, -8.346, 120, 20.774, 177.922, 23.197])

    # ë†“ëŠ” ìœ„ì¹˜ (ìž„ì‹œ: ì›ì  ê·¼ì²˜)
    p_place = posx([500, 0, 50, 0, 180, 0])
    p_place_up = posx([500, 0, 150, 0, 180, 0])

    # ========================
    # ê·¸ë¦¬í¼ í•¨ìˆ˜
    # ========================
    def grip():
        print("Gripper Close (ch3)")
        set_digital_output(1, ON)
        set_digital_output(2, OFF)
        set_digital_output(3, ON)

    def release():
        print("Gripper Open")
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        set_digital_output(3, OFF)

    # ========================
    # ìž‘ì—… ì‹œìž‘
    # ========================
    print("=== Tray Task Start ===")

    # 1. ì›ì 
    movej(p_origin, vel=VELOCITY, acc=ACC)

    release()

    # 2. íŠ¸ë ˆì´ ìœ„
    movel(p_tray_ready, vel=VELOCITY, acc=ACC)

    # 3. ë‚´ë ¤ê°€ê¸°
    movel(p_tray_pick, vel=VELOCITY, acc=ACC)

    # 4. ìž¡ê¸°
    grip()
    wait(0.5)

    # 5. ìƒìŠ¹
    movel(p_tray_up, vel=VELOCITY, acc=ACC)

    # 6. 5ë²ˆì¶• -15ë„ ê¸°ìš¸ì´ê¸°
    print("Tilt wrist -15 deg")
    from DSR_ROBOT2 import get_current_posj
    current_j = get_current_posj()

    tilt_j = current_j.copy()
    tilt_j[4] -= 15  # J5 ì¶•

    movej(tilt_j, vel=VELOCITY, acc=ACC)

    # 7. ì›ì  ë³µê·€
    movej(p_origin, vel=VELOCITY, acc=ACC)

    # 8. ë†“ê¸° ìœ„ì¹˜ ì´ë™
    movel(p_place_up, vel=VELOCITY, acc=ACC)
    movel(p_place, vel=VELOCITY, acc=ACC)

    # 9. ë†“ê¸°
    release()
    wait(0.5)

    # 10. ë‹¤ì‹œ ìƒìŠ¹
    movel(p_place_up, vel=VELOCITY, acc=ACC)

    # 11. ì›ì  ë³µê·€
    movej(p_origin, vel=VELOCITY, acc=ACC)

    print("=== Tray Task Finished ===")


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("tray_task", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        initialize_robot()
        perform_task()

    except Exception as e:
        print(e)

    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()