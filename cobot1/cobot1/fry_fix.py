import rclpy
import DR_init
import time
#ëŠë¦¬ì§€ë§Œ ì´ë•Œê¹Œì§€ ë§˜ì— ë“¤ì—ˆë˜ ë‚´ìš© 
# ================= ë¡œë´‡ ì„¤ì • ìƒìˆ˜ =================
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

# ================= ì†ë„ / ê°€ì†ë„ =================
VELOCITY = 70
ACC = 50

# ì •ë°€ ì ‘ê·¼ êµ¬ê°„ ì†ë„ / ê°€ì†ë„
SLOW_VELOCITY = 25
SLOW_ACC = 10

# íŠ€ê¹€ê¸° ì•ˆìª½ ì§„ìž… êµ¬ê°„ì€ ë” ì²œì²œížˆ
FRYER_VELOCITY = 25
FRYER_ACC = 15

# íŒŒì§€ í›„ ë“¤ì–´ì˜¬ë¦¬ëŠ” êµ¬ê°„ì€ ë” ë¶€ë“œëŸ½ê²Œ
LIFT_VELOCITY = 20
LIFT_ACC = 10

# ë””ì§€í„¸ ì¶œë ¥ ìƒíƒœ
ON, OFF = 1, 0

# ì¡°ë¦¬ ëŒ€ê¸° ì‹œê°„
COOKING_TIME = 5.0

# ê·¸ë¦¬í¼ ëŒ€ê¸° ì‹œê°„
GRIP_WAIT = 1.5
RELEASE_WAIT = 1.5

# ê¸°ë¦„ í„¸ê¸° ëŒ€ê¸°/íšŸìˆ˜ ì„¤ì •
SHAKE_REPEAT = 3

# DR_init ì„¤ì •
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


def initialize_robot():
    """ë¡œë´‡ ì´ˆê¸° ì„¤ì •"""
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

    # Tool/TCP ì„¤ì •ì„ ìœ„í•´ ìˆ˜ë™ ëª¨ë“œë¡œ ì „í™˜
    set_robot_mode(ROBOT_MODE_MANUAL)

    # Tool, TCP ì„¤ì •
    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)

    # ì‹¤ì œ ìžë™ ìš´ì „ì„ ìœ„í•´ ìžë™ ëª¨ë“œë¡œ ì „í™˜
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2)

    print("#" * 50)
    print("Initializing robot with the following settings:")
    print(f"ROBOT_ID: {ROBOT_ID}")
    print(f"ROBOT_MODEL: {ROBOT_MODEL}")
    print(f"ROBOT_TCP: {get_tcp()}")
    print(f"ROBOT_TOOL: {get_tool()}")
    print(f"ROBOT_MODE (0:ìˆ˜ë™, 1:ìžë™): {get_robot_mode()}")
    print(f"VELOCITY: {VELOCITY}")
    print(f"ACC: {ACC}")
    print("#" * 50)


def perform_strainer_task():
    """ê±°ë¦„ë§ ì§‘ê¸° â†’ íŠ€ê¹€ê¸° ë„£ê¸° â†’ ëŒ€ê¸° â†’ ì—­ìˆœ ë³µê·€"""

    from DSR_ROBOT2 import (
        posx,
        movej,
        movel,
        set_digital_output,
        wait,
        move_periodic
    )

    print("=== Strainer Task Start ===")

    # ============================================================
    # ì¢Œí‘œ ì„¤ì • ì˜ì—­
    # JSON íŒŒì¼ ìˆœì„œ ê¸°ì¤€
    # TCP: posx([x, y, z, rx, ry, rz])
    # Joint: [j1, j2, j3, j4, j5, j6]
    # ============================================================

    # ì›ì  joint ì¢Œí‘œ
    p_origin_j = [0, 0, 90, 0, 90, 0]

    # 1waypoint1
    p_1_waypoint_tcp = posx([
        -77.132, 375.785, 193.192,
        150.082, 179.944, 149.421
    ])

    p_1_waypoint_j = [
        100.258, 2.233, 87.887,
        0.029, 89.844, 99.966
    ]

    # 2grip ê±°ë¦„
    p_2_grip_tcp = posx([
        -451.011, 91.404, 83.378,
        6.214, -179.681, -80.523
    ])

    p_2_grip_j = [
        167.377, 14.748, 90.607,
        0.009, 74.344, 80.995
    ]

    # 2grip ê±°ë¦„ í›„ zì¶• ì•ˆì „ ìƒìŠ¹
    p_2_grip_lift_tcp = posx([
        -451.011, 91.404, 180.000,
        6.214, -179.681, -80.523
    ])

    # 3gripí›„ waypoint
    p_3_after_grip_tcp = posx([
        -164.281, 564.743, 146.142,
        174.124, 179.042, 87.897
    ])

    p_3_after_grip_j = [
        104.877, 32.231, 55.425,
        0.691, 91.999, 18.986
    ]

    # 4gripí›„ waypoint2
    p_4_fryer_approach_tcp = posx([
        151.810, 376.657, 42.242,
        69.567, 163.677, 160.422
    ])

    p_4_fryer_approach_j = [
        65.991, -2.709, 119.494,
        1.267, 46.923, -203.516
    ]

    # 5grip ë†“
    p_5_fryer_down_tcp = posx([
        163.689, 421.866, -155.425,
        69.264, 163.989, 160.091
    ])

    p_5_fryer_down_j = [
        67.321, 26.069, 125.071,
        1.322, 12.859, -202.788
    ]

    # 6gripë†“ê³  waypoint1
    p_6_after_place_tcp = posx([
        161.100, 462.868, 150.170,
        71.320, 164.196, 161.661
    ])

    p_6_after_place_j = [
        69.420, 4.474, 94.293,
        0.431, 65.435, -200.002
    ]

    # ê¸°ë¦„ í„¸ê¸° ëª¨ì…˜
    # ì²˜ìŒ í…ŒìŠ¤íŠ¸ëŠ” ì•½í•˜ê²Œ ì‹œìž‘í•˜ëŠ” ê²ƒì„ ì¶”ì²œ
    a_oil_shake = [0, 0, 10, 5, 0, 0]

    # ============================================================
    # ê·¸ë¦¬í¼ ì œì–´ í•¨ìˆ˜
    # ============================================================

    def grip():
        print("Gripper Close / Grip")
        set_digital_output(1, ON)
        set_digital_output(2, OFF)
        set_digital_output(3, ON)

        # ê·¸ë¦¬í¼ê°€ ì¶©ë¶„ížˆ ë‹«íž ë•Œê¹Œì§€ ëŒ€ê¸°
        wait(GRIP_WAIT)

    def release():
        print("Gripper Open / Release")
        set_digital_output(2, ON)
        set_digital_output(1, OFF)

        # ê·¸ë¦¬í¼ê°€ ì¶©ë¶„ížˆ ì—´ë¦´ ë•Œê¹Œì§€ ëŒ€ê¸°
        wait(RELEASE_WAIT)

    # ============================================================
    # ì‹¤ì œ ìž‘ì—… íë¦„
    # ============================================================

    # 0. ì›ì  ì´ë™
    print("0. movej â†’ origin")
    movej(p_origin_j, vel=VELOCITY, acc=ACC, r=20)

    # 1. ê·¸ë¦¬í¼ ì—´ê¸°
    print("1. release gripper")
    release()

    # 2. 1ë²ˆ waypointë¡œ ì´ë™
    # í° ì´ë™ì´ë¯€ë¡œ joint ì¢Œí‘œ ê¸°ë°˜ movej ì‚¬ìš©
    print("2. movej â†’ waypoint 1")
    movej(p_1_waypoint_j, vel=VELOCITY, acc=ACC, r=20)

    # 3. 2ë²ˆ grip ìœ„ì¹˜ë¡œ ì´ë™
    # ì‹¤ì œ ì§‘ê¸° ìœ„ì¹˜ì´ë¯€ë¡œ TCP ì§ì„  ì´ë™ movel ì‚¬ìš©
    print("3. movel â†’ grip strainer position")
    movel(p_2_grip_tcp, vel=SLOW_VELOCITY, acc=SLOW_ACC)

    # 4. ê±°ë¦„ë§ ì§‘ê¸°
    print("4. grip strainer")
    grip()

    # 4-1. ì§‘ì€ í›„ zì¶•ìœ¼ë¡œ ì²œì²œížˆ ì•ˆì „ ìƒìŠ¹
    print("4-1. movel â†’ grip safe lift")
    movel(
        p_2_grip_lift_tcp,
        vel=LIFT_VELOCITY,
        acc=LIFT_ACC,
        r=0
    )

    # ìƒìŠ¹ í›„ ìž ê¹ ì•ˆì • ëŒ€ê¸°
    wait(0.3)

    # 5. 3ë²ˆ grip í›„ waypointë¡œ ì´ë™
    # ë¬¼ì²´ë¥¼ ìž¡ì€ ì§í›„ì—ëŠ” ë„ˆë¬´ ë¹ ë¥´ê²Œ ì´ë™í•˜ì§€ ì•Šë„ë¡ SLOW ì‚¬ìš©
    print("5. movej â†’ after grip waypoint")
    movej(
        p_3_after_grip_j,
        vel=SLOW_VELOCITY,
        acc=SLOW_ACC,
        r=0
    )

    # 6. 4ë²ˆ íŠ€ê¹€ê¸° ì ‘ê·¼ waypointë¡œ ì´ë™
    # í° ì´ë™ êµ¬ê°„ì´ë¯€ë¡œ movej ì‚¬ìš©
    print("6. movej â†’ fryer approach waypoint")
    movej(
        p_4_fryer_approach_j,
        vel=VELOCITY,
        acc=ACC,
        r=20
    )

    # 7. 5ë²ˆ íŠ€ê¹€ê¸° down ìœ„ì¹˜ë¡œ ì´ë™
    # íŠ€ê¹€ê¸° ì•ˆìª½ ì§„ìž…ì€ ì§ì„  ì´ë™ì´ ì•ˆì „í•˜ë¯€ë¡œ movel ì‚¬ìš©
    print("7. movel â†’ fryer down / place strainer")
    movel(
        p_5_fryer_down_tcp,
        vel=FRYER_VELOCITY,
        acc=FRYER_ACC
    )

    # 8. íŠ€ê¹€ê¸° ì•ˆì— ê±°ë¦„ë§ ë†“ê¸°
    print("8. release strainer in fryer")
    release()

    # 9. 6ë²ˆ waypointë¡œ ìƒìŠ¹
    # íŠ€ê¹€ê¸°ì—ì„œ ë¹ ì§ˆ ë•ŒëŠ” TCP ê¸°ì¤€ ì§ì„  ìƒìŠ¹ì´ ì•ˆì „í•˜ë¯€ë¡œ movel ì‚¬ìš©
    print("9. movel â†’ after place waypoint")
    movel(
        p_6_after_place_tcp,
        vel=FRYER_VELOCITY,
        acc=FRYER_ACC,
        r=0
    )

    # 10. ì¡°ë¦¬ ëŒ€ê¸°
    print(f"10. cooking wait: {COOKING_TIME} sec")
    wait(COOKING_TIME)

    # ============================================================
    # ì—­ìˆœ ë³µê·€ íë¦„
    # 6 â†’ 5 â†’ grip â†’ 6 â†’ 4 â†’ 3 â†’ 2 â†’ release â†’ 1 â†’ origin
    # ============================================================

    # 11. ë‹¤ì‹œ 5ë²ˆ ìœ„ì¹˜ë¡œ ë‚´ë ¤ê°
    # íŠ€ê¹€ê¸° ì•ˆìœ¼ë¡œ ë‹¤ì‹œ ë“¤ì–´ê°€ì•¼ í•˜ë¯€ë¡œ movel ì‚¬ìš©
    print("11. movel â†’ fryer down for re-grip")
    movel(
        p_5_fryer_down_tcp,
        vel=FRYER_VELOCITY,
        acc=FRYER_ACC
    )

    # 12. ê±°ë¦„ë§ ë‹¤ì‹œ ì§‘ê¸°
    print("12. grip strainer again")
    grip()

    # 12-1. íŠ€ê¹€ê¸°ì—ì„œ ë‹¤ì‹œ ì§‘ì€ ë’¤ 6ë²ˆ waypointë¡œ ì²œì²œížˆ ìƒìŠ¹
    # grip() ì•ˆì—ì„œ wait(1.5)ê°€ ëë‚œ í›„ ì´ ë™ìž‘ì´ ì‹¤í–‰ë¨
    print("12-1. movel â†’ lift strainer from fryer")
    movel(
        p_6_after_place_tcp,
        vel=LIFT_VELOCITY,
        acc=LIFT_ACC,
        r=0
    )

    # ìƒìŠ¹ í›„ ìž ê¹ ì•ˆì • ëŒ€ê¸°
    wait(0.3)

    # 13. 4ë²ˆ waypointë¡œ ë¹ ì ¸ë‚˜ì˜¤ê¸°
    # ì´ë¯¸ 6ë²ˆ waypointê¹Œì§€ ë“¤ì–´ì˜¬ë¦° ìƒíƒœì—ì„œ 4ë²ˆ ì ‘ê·¼ waypointë¡œ ì´ë™
    print("13. movel â†’ fryer approach waypoint")
    movel(
        p_4_fryer_approach_tcp,
        vel=FRYER_VELOCITY,
        acc=FRYER_ACC,
        r=0
    )

    # 14. 3ë²ˆ waypointë¡œ ì´ë™
    # í° ì´ë™ì´ì§€ë§Œ ê±°ë¦„ë§ì„ ë“¤ê³  ìžˆìœ¼ë¯€ë¡œ ë„ˆë¬´ ë¹ ë¥´ì§€ ì•Šê²Œ ì´ë™
    print("14. movej â†’ after grip waypoint")
    movej(
        p_3_after_grip_j,
        vel=SLOW_VELOCITY,
        acc=SLOW_ACC,
        r=0
    )

    # 15. ê¸°ë¦„ í„¸ê¸°
    # í˜„ìž¬ëŠ” 3ë²ˆ waypointì—ì„œ í„¸ë„ë¡ ì„¤ì •
    print("15. move_periodic â†’ oil shaking")
    move_periodic(
        amp=a_oil_shake,
        period=1.0,
        atime=0.8,
        repeat=SHAKE_REPEAT
    )

    # í„¸ê¸° í›„ ì•ˆì • ëŒ€ê¸°
    wait(0.5)

    # 16. 2ë²ˆ ì›ëž˜ grip/place ìœ„ì¹˜ë¡œ ì´ë™
    # ë‚´ë ¤ë†“ëŠ” ì •í™•í•œ ìœ„ì¹˜ì´ë¯€ë¡œ movel ì‚¬ìš©
    print("16. movel â†’ original place position")
    movel(
        p_2_grip_tcp,
        vel=SLOW_VELOCITY,
        acc=SLOW_ACC
    )

    # 17. ê±°ë¦„ë§ ë†“ê¸°
    print("17. release strainer at original position")
    release()

    # 18. ë†“ì€ ë’¤ 2ë²ˆ lift ìœ„ì¹˜ë¡œ ì²œì²œížˆ ìƒìŠ¹
    print("18. movel â†’ place safe lift")
    movel(
        p_2_grip_lift_tcp,
        vel=LIFT_VELOCITY,
        acc=LIFT_ACC,
        r=0
    )

    # 19. 1ë²ˆ waypointë¡œ ë¹ ì ¸ë‚˜ì˜¤ê¸°
    print("19. movej â†’ waypoint 1")
    movej(
        p_1_waypoint_j,
        vel=SLOW_VELOCITY,
        acc=SLOW_ACC,
        r=0
    )

    # 20. ì›ì  ë³µê·€
    print("20. movej â†’ origin")
    movej(
        p_origin_j,
        vel=VELOCITY,
        acc=ACC,
        r=20
    )

    print("=== Strainer Task Finished ===")


def main(args=None):
    rclpy.init(args=args)

    node = rclpy.create_node("strainer_reverse_node", namespace=ROBOT_ID)

    DR_init.__dsr__node = node

    try:
        initialize_robot()
        perform_strainer_task()

    except KeyboardInterrupt:
        print("\nInterrupted by user")

    except Exception as e:
        print(f"Error: {e}")

    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()