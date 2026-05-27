#!/usr/bin/env python3

import os
import signal
import subprocess
import threading
import time

import rclpy
from std_srvs.srv import Trigger
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

# 🚨 추가: 커스텀 서비스 임포트
from cobot_interfaces.srv import Recovery


# ==========================================================
# 설정
# ==========================================================

ROBOT_ID = "dsr01"
TASK_PACKAGE = "cobot1_project"

TASK_CONFIG = {
    "seasoning": {
        "display_name": "시즈닝",
        "executable": "seasoning_task_once",
        "start_service": "seasoning/start",
        "stop_service": "seasoning/stop",
        "success_message": "Seasoning completed successfully",
    },
    "tenderizing": {
        "display_name": "연육",
        "executable": "tenderizing_task_once",
        "start_service": "tenderizing/start",
        "stop_service": "tenderizing/stop",
        "success_message": "Tenderizing completed successfully",
    },
    "frying": {
        "display_name": "튀김",
        "executable": "frying_task_once",
        "start_service": "frying/start",
        "stop_service": "frying/stop",
        "success_message": "Frying completed successfully",
    },
    "saucing": {
        "display_name": "소스",
        "executable": "saucing_task_once",
        "start_service": "saucing/start",
        "stop_service": "saucing/stop",
        "success_message": "Saucing completed successfully",
    },
    "recovery": {
        "display_name": "복구",
        "executable": "recovery_task_once_cho_1",
        "start_service": "recovery/start",
        "stop_service": "recovery/stop",
        "success_message": "Recovery completed successfully",
    },
}


# ==========================================================
# 전역 상태
# ==========================================================

task_lock = threading.Lock()
current_process = None
current_task_key = None
stop_requested = False


# ==========================================================
# subprocess 관리
# ==========================================================

def build_task_command(task_key):
    executable = TASK_CONFIG[task_key]["executable"]

    return [
        "ros2",
        "run",
        TASK_PACKAGE,
        executable
    ]


def is_process_running():
    global current_process

    return current_process is not None and current_process.poll() is None


def kill_process_group(sig, sig_name):
    global current_process

    if current_process is None:
        return False

    if current_process.poll() is not None:
        return False

    try:
        pgid = os.getpgid(current_process.pid)
        print(f"[STOP] Sending {sig_name} to process group pgid={pgid}", flush=True)
        os.killpg(pgid, sig)
        return True

    except ProcessLookupError:
        print("[STOP] Process group already gone", flush=True)
        return False

    except Exception as e:
        print(f"[STOP] Failed to send {sig_name}: {e}", flush=True)
        return False


def wait_process_exit(timeout_sec):
    global current_process

    if current_process is None:
        return True

    try:
        current_process.wait(timeout=timeout_sec)
        return True

    except subprocess.TimeoutExpired:
        return False


def terminate_current_process():
    """
    현재 실행 중인 task subprocess process group 전체 종료.

    ros2 run 부모 프로세스만 죽이면 실제 task child가 살아남을 수 있으므로,
    반드시 os.killpg()로 process group 전체를 종료한다.
    """
    global current_process

    if current_process is None:
        print("[STOP] No current process", flush=True)
        return

    if current_process.poll() is not None:
        print("[STOP] Process already exited", flush=True)
        return

    print("[STOP] Terminating current task process group...", flush=True)

    kill_process_group(signal.SIGINT, "SIGINT")

    if wait_process_exit(timeout_sec=3.0):
        print("[STOP] Process group stopped by SIGINT", flush=True)
        return

    kill_process_group(signal.SIGTERM, "SIGTERM")

    if wait_process_exit(timeout_sec=3.0):
        print("[STOP] Process group terminated by SIGTERM", flush=True)
        return

    kill_process_group(signal.SIGKILL, "SIGKILL")

    if wait_process_exit(timeout_sec=2.0):
        print("[STOP] Process group killed by SIGKILL", flush=True)
        return

    print("[STOP] WARNING: process group may still be alive", flush=True)


def cleanup_leftover_processes():
    """
    이전 테스트에서 남은 task_once 프로세스를 정리한다.
    서버 시작 시 1회 수행.
    """
    print("[CLEANUP] Checking leftover task_once processes...", flush=True)

    patterns = [
        "seasoning_task_once",
        "tenderizing_task_once",
        "frying_task_once",
        "saucing_task_once",
        "recovery_task_once",
        "ros2 run cobot1_project seasoning_task_once",
        "ros2 run cobot1_project tenderizing_task_once",
        "ros2 run cobot1_project frying_task_once",
        "ros2 run cobot1_project saucing_task_once",
        "ros2 run cobot1_project recovery_task_once",
    ]

    for pattern in patterns:
        try:
            subprocess.run(
                ["pkill", "-f", pattern],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL
            )
        except Exception as e:
            print(f"[CLEANUP] pkill failed for pattern={pattern}: {e}", flush=True)

    time.sleep(0.5)
    print("[CLEANUP] Cleanup done", flush=True)


# ==========================================================
# Service callback factory
# ==========================================================

def make_start_callback(task_key):
    def start_callback(request, response):
        global current_process, current_task_key, stop_requested

        config = TASK_CONFIG[task_key]
        display_name = config["display_name"]

        print(f"[SERVICE] /{ROBOT_ID}/{config['start_service']} request received", flush=True)

        if not task_lock.acquire(blocking=False):
            response.success = False
            response.message = f"로봇이 이미 다른 작업을 수행 중입니다. current_task={current_task_key}"
            print(f"[SERVICE] Rejected: current_task={current_task_key}", flush=True)
            return response

        stop_requested = False
        current_process = None
        current_task_key = task_key

        try:
            task_command = build_task_command(task_key)

            # 🚨 핵심 변경점: 리커버리일 경우 서브프로세스 인자에 파라미터 추가
            if task_key == "recovery":
                # request에서 failed_task 값을 꺼내옵니다.
                failed_task_name = getattr(request, 'failed_task', 'NONE')
                task_command.extend(["--ros-args", "-p", f"failed_task:={failed_task_name}"])

                
            print(f"[SERVICE] Starting {display_name} subprocess...", flush=True)
            print(f"[SERVICE] Command: {' '.join(task_command)}", flush=True)

            current_process = subprocess.Popen(
                task_command,
                stdout=None,
                stderr=None,
                stdin=subprocess.DEVNULL,
                start_new_session=True
            )

            while True:
                ret = current_process.poll()

                if ret is not None:
                    break

                time.sleep(0.1)

            print(f"[SERVICE] {display_name} subprocess finished. returncode={ret}", flush=True)

            if stop_requested:
                response.success = False
                response.message = "STOPPED_BY_USER"
                print(f"[SERVICE] {display_name} stopped by user", flush=True)

            elif ret == 0:
                response.success = True
                response.message = config["success_message"]
                print(f"[SERVICE] {display_name} completed successfully", flush=True)

            elif ret in [-signal.SIGINT, -signal.SIGTERM, 130, 143]:
                response.success = False
                response.message = "STOPPED_BY_USER"
                print(f"[SERVICE] {display_name} interrupted", flush=True)

            else:
                response.success = False
                response.message = f"{display_name} failed. returncode={ret}"
                print(f"[SERVICE] {display_name} failed. returncode={ret}", flush=True)

        except Exception as e:
            response.success = False
            response.message = f"{display_name} service error: {e}"
            print(f"[SERVICE] Exception in {display_name}: {e}", flush=True)

        finally:
            current_process = None
            current_task_key = None
            stop_requested = False

            if task_lock.locked():
                task_lock.release()

            print("[SERVICE] Ready for next task request", flush=True)

        return response

    return start_callback


def make_stop_callback(task_key):
    def stop_callback(request, response):
        global stop_requested

        config = TASK_CONFIG[task_key]
        display_name = config["display_name"]

        print(f"[SERVICE] /{ROBOT_ID}/{config['stop_service']} request received", flush=True)

        if not task_lock.locked() or not is_process_running():
            response.success = False
            response.message = f"현재 실행 중인 {display_name} 작업이 없습니다."
            print(f"[SERVICE] STOP rejected: no running {display_name} task", flush=True)
            return response

        if current_task_key != task_key:
            response.success = False
            response.message = f"현재 실행 중인 작업은 {current_task_key}입니다. {task_key} stop은 거부됩니다."
            print(
                f"[SERVICE] STOP rejected: requested={task_key}, current={current_task_key}",
                flush=True
            )
            return response

        stop_requested = True

        terminate_current_process()

        if is_process_running():
            response.success = False
            response.message = "STOP_FAILED_PROCESS_STILL_RUNNING"
            print("[SERVICE] STOP failed: process still running", flush=True)
            return response

        response.success = True
        response.message = "STOP_REQUESTED"
        print(f"[SERVICE] STOP completed for {display_name}", flush=True)

        return response

    return stop_callback


def heartbeat_callback():
    running = is_process_running()
    print(
        f"[HEARTBEAT] all_task_service_server alive | "
        f"task_running={running} | current_task={current_task_key}",
        flush=True
    )


# ==========================================================
# main
# ==========================================================

def main(args=None):
    global current_process

    rclpy.init(args=args)

    node = rclpy.create_node("all_task_service_server", namespace=ROBOT_ID)

    callback_group = ReentrantCallbackGroup()

    try:
        cleanup_leftover_processes()

        # 모든 task start/stop service 생성
        for task_key, config in TASK_CONFIG.items():

            # 🚨 잘 수정하신 부분!
            start_srv_type = Recovery if task_key == "recovery" else Trigger
            
            node.create_service(
                start_srv_type,
                config["start_service"],
                make_start_callback(task_key),
                callback_group=callback_group
            )

            node.create_service(
                Trigger,
                config["stop_service"],
                make_stop_callback(task_key),
                callback_group=callback_group
            )

        node.heartbeat_timer = node.create_timer(
            2.0,
            heartbeat_callback,
            callback_group=callback_group
        )

        print("#" * 60, flush=True)
        print("All task subprocess service server is ready.", flush=True)
        print("Services:", flush=True)
        for task_key, config in TASK_CONFIG.items():
            print(f"  /{ROBOT_ID}/{config['start_service']}", flush=True)
            print(f"  /{ROBOT_ID}/{config['stop_service']}", flush=True)
        print("#" * 60, flush=True)

        # 🚨 복구된 부분: 노드를 계속 대기하게 만드는 핵심 코드
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()

    # 🚨 복구된 부분: 키보드 인터럽트 예외 처리 구문
    except KeyboardInterrupt:
        print("\nInterrupted by user", flush=True)
        if is_process_running():
            terminate_current_process()

    except Exception as e:
        print(f"Error: {e}", flush=True)
        if is_process_running():
            terminate_current_process()

    finally:
        if is_process_running():
            terminate_current_process()

        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()