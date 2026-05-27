#!/usr/bin/env python3

import time
import threading

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from cobot_interfaces.srv import Recovery

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup


class CentralControllerNode(Node):
    """
    중앙 컨트롤러 노드

    역할:
    1. app.py로부터 start / stop / recovery / state 요청을 받는다.
    2. 실제 task node의 /dsr01/{task}/start, /stop 서비스를 호출한다.
    3. 작업 도중 STOP 요청이 들어오면 현재 task의 /stop 서비스를 호출한다.
    4. STOP 완료 후 recovery 수행을 허용한다.
    5. recovery 완료 후 정지했던 공정을 처음부터 다시 수행할 수 있게 한다.
    """

    def __init__(self):
        super().__init__("central_controller_node")

        self.callback_group = ReentrantCallbackGroup()

        # ======================================================
        # Controller 상태 변수
        # ======================================================
        self.state_lock = threading.Lock()

        self.current_state = "IDLE"
        self.current_task = None
        self.stopped_task = None

        self.robot_busy = False
        self.stop_requested_by_user = False

        self.last_error = ""
        self.last_message = "Controller initialized"

        # 현재 실행 중인 worker thread
        self.task_thread = None
        self.recovery_thread = None

        # ======================================================
        # 실제 Task 노드로 보내는 Service Client
        # ======================================================
        self.task_start_clients = {
            "SEASONING": self.create_client(
                Trigger,
                "/dsr01/seasoning/start",
                callback_group=self.callback_group
            ),
            "TENDERIZING": self.create_client(
                Trigger,
                "/dsr01/tenderizing/start",
                callback_group=self.callback_group
            ),
            "FRYING": self.create_client(
                Trigger,
                "/dsr01/frying/start",
                callback_group=self.callback_group
            ),
            "SAUCING": self.create_client(
                Trigger,
                "/dsr01/saucing/start",
                callback_group=self.callback_group
            ),
        }

        self.task_stop_clients = {
            "SEASONING": self.create_client(
                Trigger,
                "/dsr01/seasoning/stop",
                callback_group=self.callback_group
            ),
            "TENDERIZING": self.create_client(
                Trigger,
                "/dsr01/tenderizing/stop",
                callback_group=self.callback_group
            ),
            "FRYING": self.create_client(
                Trigger,
                "/dsr01/frying/stop",
                callback_group=self.callback_group
            ),
            "SAUCING": self.create_client(
                Trigger,
                "/dsr01/saucing/stop",
                callback_group=self.callback_group
            ),
        }

    # 🚨 [수정 포인트 1] Recovery 클라이언트를 커스텀 서비스 타입으로 생성
        self.recovery_client = self.create_client(
            Recovery,
            "/dsr01/recovery/start",
            callback_group=self.callback_group
        )
        # ======================================================
        # app.py가 호출할 Controller Service Server
        # Trigger 구조 유지 때문에 공정별 start 서비스는 분리
        # ======================================================
        self.create_service(
            Trigger,
            "/cobot/controller/seasoning/start",
            self.handle_start_seasoning,
            callback_group=self.callback_group
        )

        self.create_service(
            Trigger,
            "/cobot/controller/tenderizing/start",
            self.handle_start_tenderizing,
            callback_group=self.callback_group
        )

        self.create_service(
            Trigger,
            "/cobot/controller/frying/start",
            self.handle_start_frying,
            callback_group=self.callback_group
        )

        self.create_service(
            Trigger,
            "/cobot/controller/saucing/start",
            self.handle_start_saucing,
            callback_group=self.callback_group
        )

        self.create_service(
            Trigger,
            "/cobot/controller/stop",
            self.handle_stop,
            callback_group=self.callback_group
        )

        self.create_service(
            Trigger,
            "/cobot/controller/recovery/start",
            self.handle_recovery,
            callback_group=self.callback_group
        )

        self.create_service(
            Trigger,
            "/cobot/controller/state",
            self.handle_state,
            callback_group=self.callback_group
        )

        self.get_logger().info("Central Controller Node is ready.")
        self.print_service_info()

    # ==========================================================
    # Start Service Wrappers
    # ==========================================================

    def handle_start_seasoning(self, request, response):
        return self.handle_start_task("SEASONING", response)

    def handle_start_tenderizing(self, request, response):
        return self.handle_start_task("TENDERIZING", response)

    def handle_start_frying(self, request, response):
        return self.handle_start_task("FRYING", response)

    def handle_start_saucing(self, request, response):
        return self.handle_start_task("SAUCING", response)

    # ==========================================================
    # Start Task 핵심 로직
    # ==========================================================

    def handle_start_task(self, task_name, response):
        """
        app.py에서 특정 공정 start 요청이 들어왔을 때 실행된다.

        중요한 점:
        - 이 콜백은 실제 로봇 작업 완료까지 기다리지 않는다.
        - worker thread만 시작하고 즉시 response를 반환한다.
        - 그래야 작업 중 /cobot/controller/stop 요청을 받을 수 있다.
        """
        with self.state_lock:
            allowed, reason = self.can_start_task(task_name)

            if not allowed:
                response.success = False
                response.message = reason
                self.get_logger().warning(f"[START REJECTED] {reason}")
                return response

            # READY_TO_RETRY 상태에서 정지했던 공정을 재시작하는 경우
            if self.current_state == "READY_TO_RETRY":
                self.get_logger().info(
                    f"[RETRY] Restarting stopped task: {task_name}"
                )
                self.stopped_task = None

            self.current_state = "TASK_RUNNING"
            self.current_task = task_name
            self.robot_busy = True
            self.stop_requested_by_user = False
            self.last_error = ""
            self.last_message = f"{task_name} task started"

            self.get_logger().info(
                f"[STATE] state={self.current_state}, current_task={self.current_task}"
            )

        # 실제 task start 호출은 worker thread에서 수행
        self.task_thread = threading.Thread(
            target=self.run_task_worker,
            args=(task_name,),
            daemon=True
        )
        self.task_thread.start()

        response.success = True
        response.message = f"{task_name} task accepted by controller"
        return response

    def can_start_task(self, task_name):
        if task_name not in self.task_start_clients:
            return False, f"Unknown task: {task_name}"

        if self.current_state in ["TASK_RUNNING", "STOP_REQUESTED", "RECOVERY_RUNNING"]:
            return False, (
                f"Cannot start {task_name}. "
                f"System is busy. state={self.current_state}, current_task={self.current_task}"
            )

        if self.current_state == "STOPPED":
            return False, "Recovery is required before retry."

        if self.current_state == "ERROR":
            return False, f"System is in ERROR state: {self.last_error}"

        if self.current_state == "READY_TO_RETRY":
            if self.stopped_task != task_name:
                return False, (
                    f"READY_TO_RETRY state allows only stopped task. "
                    f"stopped_task={self.stopped_task}, requested={task_name}"
                )

        # IDLE 또는 READY_TO_RETRY에서 허용
        return True, "Allowed"

    # ==========================================================
    # Task Worker
    # ==========================================================

    def run_task_worker(self, task_name):
        """
        실제 /dsr01/{task}/start 서비스를 호출하고 결과를 기다리는 worker.
        """
        self.get_logger().info(f"[WORKER] Calling {task_name} start service")

        success, msg = self.call_service_sync(
            self.task_start_clients[task_name],
            service_name=f"/dsr01/{task_name.lower()}/start",
            timeout_sec=5.0
        )

        with self.state_lock:
            self.robot_busy = False
            self.current_task = None

            if success:
                self.current_state = "IDLE"
                self.stop_requested_by_user = False
                self.last_error = ""
                self.last_message = f"{task_name} completed successfully: {msg}"

                self.get_logger().info(
                    f"[TASK DONE] {task_name} completed. state -> IDLE"
                )

            else:
                # 사용자가 STOP을 눌러서 실패 response가 돌아온 경우
                if self.stop_requested_by_user:
                    self.current_state = "STOPPED"
                    self.stopped_task = task_name
                    self.stop_requested_by_user = False
                    self.last_error = ""
                    self.last_message = (
                        f"{task_name} stopped by user. Recovery is required."
                    )

                    self.get_logger().warning(
                        f"[TASK STOPPED] {task_name} stopped by user. state -> STOPPED"
                    )

                # 일반 작업 실패
                else:
                    self.current_state = "ERROR"
                    self.stopped_task = task_name  # 🚨 [수정 포인트 2] 에러 발생 시에도 실패한 작업 기억
                    self.last_error = f"{task_name} failed: {msg}"
                    self.last_message = self.last_error

                    self.get_logger().error(
                        f"[TASK ERROR] {self.last_error}. state -> ERROR"
                    )

    # ==========================================================
    # Stop Logic
    # ==========================================================

    def handle_stop(self, request, response):
        """
        app.py의 /api/task/stop에서 호출된다.

        동작:
        1. 현재 TASK_RUNNING인지 확인
        2. current_task에 해당하는 /dsr01/{task}/stop 호출
        3. task node는 stop_requested=True로 만들고 즉시 응답
        4. 실제 task start response가 돌아오면 worker가 STOPPED로 상태 변경
        """
        with self.state_lock:
            if self.current_state != "TASK_RUNNING":
                response.success = False
                response.message = (
                    f"STOP rejected. No running task. state={self.current_state}"
                )
                self.get_logger().warning(response.message)
                return response

            if self.current_task is None:
                response.success = False
                response.message = "STOP rejected. current_task is None."
                self.get_logger().warning(response.message)
                return response

            task_name = self.current_task
            self.current_state = "STOP_REQUESTED"
            self.stop_requested_by_user = True
            self.last_message = f"STOP requested for {task_name}"

            self.get_logger().warning(
                f"[STOP REQUESTED] task={task_name}, state -> STOP_REQUESTED"
            )

        stop_client = self.task_stop_clients.get(task_name)

        if stop_client is None:
            with self.state_lock:
                self.current_state = "ERROR"
                self.last_error = f"No stop client for task: {task_name}"
                self.last_message = self.last_error

            response.success = False
            response.message = self.last_error
            return response

        success, msg = self.call_service_sync(
            stop_client,
            service_name=f"/dsr01/{task_name.lower()}/stop",
            timeout_sec=3.0
        )

        if not success:
            with self.state_lock:
                self.current_state = "ERROR"
                self.robot_busy = False
                self.current_task = None
                self.last_error = f"Failed to request STOP for {task_name}: {msg}"
                self.last_message = self.last_error

            response.success = False
            response.message = self.last_error
            self.get_logger().error(self.last_error)
            return response

        response.success = True
        response.message = f"STOP request sent to {task_name}: {msg}"
        return response

    # ==========================================================
    # Recovery Logic
    # ==========================================================

    def handle_recovery(self, request, response):
        """
        app.py의 /api/recovery/start에서 호출된다.

        STOPPED 또는 ERROR 상태에서만 복구 허용.
        복구도 worker thread에서 수행하고 즉시 응답한다.
        """
        with self.state_lock:
            if self.current_state not in ["STOPPED", "ERROR"]:
                response.success = False
                response.message = (
                    f"Recovery rejected. state={self.current_state}. "
                    f"Recovery is allowed only in STOPPED or ERROR state."
                )
                self.get_logger().warning(response.message)
                return response

            self.current_state = "RECOVERY_RUNNING"
            self.robot_busy = True
            self.last_message = "Recovery task started"

            self.get_logger().info("[RECOVERY] state -> RECOVERY_RUNNING")

        self.recovery_thread = threading.Thread(
            target=self.run_recovery_worker,
            daemon=True
        )
        self.recovery_thread.start()

        response.success = True
        response.message = "Recovery task accepted by controller"
        return response

    def run_recovery_worker(self):
        # 🚨 [수정 포인트 3] 실패/중지되었던 작업의 이름을 가져옴
        with self.state_lock:
            failed_task_name = self.stopped_task if self.stopped_task else "UNKNOWN"

        # 커스텀 서비스용 동기식 호출 함수 사용
        success, msg = self.call_recovery_service_sync(
            self.recovery_client,
            failed_task=failed_task_name,
            service_name="/dsr01/recovery/start",
            timeout_sec=5.0
        )

        with self.state_lock:
            self.robot_busy = False

            if success:
                self.current_state = "RECOVERY_DONE"
                self.last_error = ""
                self.last_message = f"Recovery completed: {msg}"

                self.get_logger().info("[RECOVERY DONE] state -> RECOVERY_DONE")

                # RECOVERY_DONE은 잠깐 거쳐가는 상태로 두고 바로 READY_TO_RETRY로 전이
                self.current_state = "READY_TO_RETRY"
                self.last_message = (
                    f"Recovery done. Ready to retry stopped_task={self.stopped_task}"
                )

                self.get_logger().info(
                    f"[READY TO RETRY] stopped_task={self.stopped_task}"
                )

            else:
                self.current_state = "ERROR"
                self.last_error = f"Recovery failed: {msg}"
                self.last_message = self.last_error

                self.get_logger().error(
                    f"[RECOVERY ERROR] {self.last_error}. state -> ERROR"
                )

    # ==========================================================
    # State Service
    # ==========================================================

    def handle_state(self, request, response):
        """
        app.py의 /api/system/state에서 호출된다.

        Trigger response.message 문자열로 상태를 반환한다.
        app.py에서 파싱하기 쉽게 key=value 형태 유지.
        """
        with self.state_lock:
            response.success = True
            response.message = (
                f"state={self.current_state}, "
                f"current_task={self.current_task}, "
                f"stopped_task={self.stopped_task}, "
                f"robot_busy={self.robot_busy}, "
                f"last_error={self.last_error}, "
                f"message={self.last_message}"
            )

        return response

    # ==========================================================
    # 공통 Service Call 함수
    # ==========================================================

    def call_service_sync(self, client, service_name="", timeout_sec=5.0):
        """
        service client를 동기식으로 호출한다.
        이 함수는 controller 내부 worker thread 또는 stop callback에서 사용된다.
        """
        self.get_logger().info(f"[WAIT] Waiting for service: {service_name}")

        if not client.wait_for_service(timeout_sec=timeout_sec):
            return False, f"Service offline: {service_name}"

        req = Trigger.Request()
        future = client.call_async(req)

        self.get_logger().info(f"[CALL] {service_name}")

        while rclpy.ok() and not future.done():
            time.sleep(0.05)

        try:
            result = future.result()

            if result is None:
                return False, f"Service returned None: {service_name}"

            self.get_logger().info(
                f"[RESULT] {service_name}: success={result.success}, message={result.message}"
            )

            return result.success, result.message

        except Exception as e:
            return False, str(e)
        
# 🚨 [수정 포인트 4] Recovery 커스텀 서비스 전용 동기식 호출 함수 추가
    def call_recovery_service_sync(self, client, failed_task, service_name="", timeout_sec=5.0):
        """Recovery 커스텀 서비스를 동기식으로 호출하고, failed_task 데이터를 전달한다."""
        self.get_logger().info(f"[WAIT] Waiting for Recovery service: {service_name}")

        if not client.wait_for_service(timeout_sec=timeout_sec):
            return False, f"Recovery Service offline: {service_name}"

        # Recovery 타입의 Request 객체 생성
        req = Recovery.Request()
        req.failed_task = failed_task  # 이전 작업 상태 담기

        future = client.call_async(req)

        self.get_logger().info(f"[CALL] {service_name} with failed_task='{failed_task}'")

        while rclpy.ok() and not future.done():
            time.sleep(0.05)

        try:
            result = future.result()
            if result is None:
                return False, f"Service returned None: {service_name}"
            self.get_logger().info(f"[RESULT] {service_name}: success={result.success}, msg={result.message}")
            return result.success, result.message
        except Exception as e:
            return False, str(e)

    # ==========================================================
    # 유틸
    # ==========================================================

    def print_service_info(self):
        self.get_logger().info("Controller service servers:")
        self.get_logger().info("  /cobot/controller/seasoning/start")
        self.get_logger().info("  /cobot/controller/tenderizing/start")
        self.get_logger().info("  /cobot/controller/frying/start")
        self.get_logger().info("  /cobot/controller/saucing/start")
        self.get_logger().info("  /cobot/controller/stop")
        self.get_logger().info("  /cobot/controller/recovery/start")
        self.get_logger().info("  /cobot/controller/state")

        self.get_logger().info("Controller calls task services:")
        self.get_logger().info("  /dsr01/seasoning/start, /dsr01/seasoning/stop")
        self.get_logger().info("  /dsr01/tenderizing/start, /dsr01/tenderizing/stop")
        self.get_logger().info("  /dsr01/frying/start, /dsr01/frying/stop")
        self.get_logger().info("  /dsr01/saucing/start, /dsr01/saucing/stop")
        self.get_logger().info("  /dsr01/recovery/start")


def main(args=None):
    rclpy.init(args=args)

    node = CentralControllerNode()

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        node.get_logger().info("Central Controller interrupted by user.")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()