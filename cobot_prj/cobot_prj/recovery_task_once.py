#!/usr/bin/env python3

import signal
import sys
import time

import rclpy
import DR_init


ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

RECOVERY_VEL = 20
RECOVERY_ACC = 20

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

stop_requested = False


class StopRequestedException(Exception):
    pass


def signal_handler(signum, frame):
    global stop_requested
    print(f"[RECOVERY_ONCE] Signal received: {signum}", flush=True)
    stop_requested = True


def check_stop():
    if stop_requested:
        raise StopRequestedException("STOPPED_BY_USER")


def initialize_robot():
    from DSR_ROBOT2 import (
        set_tool, set_tcp,
        ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
        set_robot_mode
    )

    set_robot_mode(ROBOT_MODE_MANUAL)
    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)

    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2)


def perform_recovery_task():
    from DSR_ROBOT2 import movej, wait

    J_HOME = [0, 0, 90, 0, 90, 0]
    J_ROTATE_90 = [90, 0, 90, 0, 90, 0]

    print("[RECOVERY_ONCE] Move to HOME", flush=True)
    check_stop()
    movej(J_HOME, vel=RECOVERY_VEL, acc=RECOVERY_ACC)
    check_stop()
    wait(0.5)
    check_stop()

    for i in range(2):
        print(f"[RECOVERY_ONCE] Recovery rotation cycle {i + 1}/2", flush=True)

        movej(J_ROTATE_90, vel=RECOVERY_VEL, acc=RECOVERY_ACC)
        check_stop()
        wait(0.5)
        check_stop()

        movej(J_HOME, vel=RECOVERY_VEL, acc=RECOVERY_ACC)
        check_stop()
        wait(0.5)
        check_stop()

    print("[RECOVERY_ONCE] Recovery motion finished", flush=True)


def main(args=None):
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    rclpy.init(args=args)

    node = rclpy.create_node("recovery_task_once", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        initialize_robot()
        check_stop()

        perform_recovery_task()

        print("[RECOVERY_ONCE] Recovery task completed successfully", flush=True)

        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)

    except StopRequestedException:
        print("[RECOVERY_ONCE] Recovery task stopped by user", flush=True)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(130)

    except KeyboardInterrupt:
        print("[RECOVERY_ONCE] KeyboardInterrupt received", flush=True)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(130)

    except Exception as e:
        print(f"[RECOVERY_ONCE] Recovery task failed: {e}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)


if __name__ == "__main__":
    main()