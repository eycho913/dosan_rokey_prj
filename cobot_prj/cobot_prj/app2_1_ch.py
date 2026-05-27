from flask import Flask, request, jsonify, session
from flask_sqlalchemy import SQLAlchemy
from flask_cors import CORS
from werkzeug.security import generate_password_hash, check_password_hash
from datetime import datetime
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
import threading
import time


app = Flask(__name__)

# ==========================================================
# Flask / DB 설정
# ==========================================================
app.config['SECRET_KEY'] = 'robotics_engineer_secret_2026'
app.config['SQLALCHEMY_DATABASE_URI'] = 'sqlite:///robot_proc.db'
app.config['SQLALCHEMY_TRACK_MODIFICATIONS'] = False

# Vite 프론트엔드 CORS 허용
CORS(
    app,
    supports_credentials=True,
    resources={
        r"/api/*": {
            "origins": [
                "http://localhost:5173",
                "http://127.0.0.1:5173"
            ]
        }
    }
)

db = SQLAlchemy(app)


# ==========================================================
# 로그인 체크 헬퍼
# ==========================================================
def is_logged_in():
    return 'user_id' in session


# ==========================================================
# DB 모델 정의
# ==========================================================
class User(db.Model):
    __tablename__ = 'users'

    id = db.Column(db.Integer, primary_key=True)
    username = db.Column(db.String(80), unique=True, nullable=False)
    password_hash = db.Column(db.String(120), nullable=False)
    role = db.Column(db.String(20), default='operator')
    created_at = db.Column(db.DateTime, default=datetime.now)


class Job(db.Model):
    __tablename__ = 'jobs'

    job_id = db.Column(db.Integer, primary_key=True, autoincrement=True)
    start_time = db.Column(db.DateTime, default=datetime.now)
    end_time = db.Column(db.DateTime)
    final_status = db.Column(db.String(20), default='RUNNING')

    tasks = db.relationship('Task', backref='job', lazy=True)


class Task(db.Model):
    __tablename__ = 'tasks'

    task_id = db.Column(db.Integer, primary_key=True, autoincrement=True)
    job_id = db.Column(db.Integer, db.ForeignKey('jobs.job_id'), nullable=False)
    task_name = db.Column(db.String(50), nullable=False)
    start_time = db.Column(db.DateTime, default=datetime.now)
    end_time = db.Column(db.DateTime)
    status = db.Column(db.String(20), default='RUNNING')

    logs = db.relationship('RobotLog', backref='task', lazy=True)


class RobotLog(db.Model):
    __tablename__ = 'robot_logs'

    id = db.Column(db.Integer, primary_key=True, autoincrement=True)
    task_id = db.Column(db.Integer, db.ForeignKey('tasks.task_id'), nullable=False)
    log_level = db.Column(db.String(10))
    message = db.Column(db.Text)
    created_at = db.Column(db.DateTime, default=datetime.now)


# ==========================================================
# ROS 2 Bridge Node
# app.py는 이제 각 Task 노드가 아니라 central_controller_node만 호출한다.
# ==========================================================
class RobotBridgeNode(Node):
    def __init__(self):
        super().__init__('flask_ros_bridge')

        # ------------------------------------------------------
        # Controller service clients
        # ------------------------------------------------------
        self.service_clients = {
            'SEASONING': self.create_client(
                Trigger,
                '/cobot/controller/seasoning/start'
            ),
            'TENDERIZING': self.create_client(
                Trigger,
                '/cobot/controller/tenderizing/start'
            ),
            'FRYING': self.create_client(
                Trigger,
                '/cobot/controller/frying/start'
            ),
            'SAUCING': self.create_client(
                Trigger,
                '/cobot/controller/saucing/start'
            ),
            'STOP': self.create_client(
                Trigger,
                '/cobot/controller/stop'
            ),
            'RECOVERY': self.create_client(
                Trigger,
                '/cobot/controller/recovery/start'
            ),
            'STATE': self.create_client(
                Trigger,
                '/cobot/controller/state'
            ),
        }

    def call_controller_sync(self, command_name, timeout_sec=5.0):
        """
        Controller service를 동기식으로 호출한다.

        주의:
        - /api/task/start는 로봇 작업 완료까지 기다리지 않는다.
        - controller_node가 작업 시작 요청을 받고 즉시 response를 반환해야 한다.
        - 실제 로봇 작업은 controller_node 내부 worker thread에서 진행된다.
        """
        cli = self.service_clients.get(command_name)

        if cli is None:
            return False, f"Unknown controller command: {command_name}"

        if not cli.wait_for_service(timeout_sec=timeout_sec):
            return False, f"Controller service offline: {command_name}"

        req = Trigger.Request()
        future = cli.call_async(req)

        while rclpy.ok() and not future.done():
            time.sleep(0.05)

        try:
            response = future.result()

            if response is None:
                return False, f"Controller returned None: {command_name}"

            return response.success, response.message

        except Exception as e:
            return False, str(e)


ros_node = None


# ==========================================================
# API 엔드포인트
# ==========================================================

@app.route('/api/login', methods=['POST'])
def login():
    data = request.json

    if not data:
        return jsonify({"status": "fail", "message": "No request data"}), 400

    user = User.query.filter_by(username=data.get('username')).first()

    if user and check_password_hash(user.password_hash, data.get('password', '')):
        session['user_id'] = user.id
        session['username'] = user.username

        return jsonify({
            "status": "success",
            "username": user.username
        })

    return jsonify({"status": "fail"}), 401


@app.route('/api/logout', methods=['POST'])
def logout():
    session.clear()
    return jsonify({"status": "success"})


@app.route('/api/job/start', methods=['POST'])
def start_job():
    if not is_logged_in():
        return jsonify({
            "status": "error",
            "message": "Unauthorized"
        }), 403

    new_job = Job()
    db.session.add(new_job)
    db.session.commit()

    return jsonify({
        "status": "success",
        "job_id": new_job.job_id
    })


@app.route('/api/task/start', methods=['POST'])
def start_task():
    """
    작업 시작 API.

    기존:
    - app.py가 /dsr01/{task}/start를 직접 호출
    - 로봇 작업 완료까지 기다림

    변경:
    - app.py가 /cobot/controller/{task}/start를 호출
    - controller가 작업 시작만 접수하고 즉시 응답
    - 실제 작업 상태는 /api/system/state로 확인
    """
    if not is_logged_in():
        return jsonify({
            "status": "error",
            "message": "Unauthorized"
        }), 403

    data = request.json

    if not data:
        return jsonify({
            "status": "error",
            "message": "No request data"
        }), 400

    task_name = data.get('task_name')
    job_id = data.get('job_id')

    if not task_name:
        return jsonify({
            "status": "error",
            "message": "task_name is required"
        }), 400

    if not job_id:
        return jsonify({
            "status": "error",
            "message": "job_id is required"
        }), 400

    task_name = task_name.upper()

    if task_name not in ['SEASONING', 'TENDERIZING', 'FRYING', 'SAUCING']:
        return jsonify({
            "status": "error",
            "message": f"Unknown task_name: {task_name}"
        }), 400

    # ------------------------------------------------------
    # DB에 Task 생성
    # ------------------------------------------------------
    new_task = Task(
        job_id=job_id,
        task_name=task_name,
        status="RUNNING"
    )
    db.session.add(new_task)
    db.session.commit()

    # ------------------------------------------------------
    # 시작 로그 저장
    # ------------------------------------------------------
    start_log = RobotLog(
        task_id=new_task.task_id,
        log_level="info",
        message=f"{task_name} 공정 시작 요청 → controller 전송"
    )
    db.session.add(start_log)
    db.session.commit()

    # ------------------------------------------------------
    # Controller 호출
    # ------------------------------------------------------
    if ros_node is None:
        success = False
        msg = "ROS bridge node is not initialized"
    else:
        success, msg = ros_node.call_controller_sync(task_name)

    # ------------------------------------------------------
    # Controller가 거부한 경우 DB 상태 갱신
    # 예: 이미 작업 중, READY_TO_RETRY에서 다른 공정 요청 등
    # ------------------------------------------------------
    if not success:
        new_task.status = "FAILED"
        new_task.end_time = datetime.now()

        fail_log = RobotLog(
            task_id=new_task.task_id,
            log_level="error",
            message=f"{task_name} 시작 실패: {msg}"
        )
        db.session.add(fail_log)
        db.session.commit()

        return jsonify({
            "task_id": new_task.task_id,
            "status": "fail",
            "message": msg
        }), 400

    # ------------------------------------------------------
    # 성공은 "작업 완료"가 아니라 "작업 시작 접수 성공" 의미
    # ------------------------------------------------------
    accepted_log = RobotLog(
        task_id=new_task.task_id,
        log_level="info",
        message=f"{task_name} 작업 시작 접수 완료: {msg}"
    )
    db.session.add(accepted_log)
    db.session.commit()

    return jsonify({
        "task_id": new_task.task_id,
        "status": "started",
        "message": msg
    })


@app.route('/api/task/stop', methods=['POST'])
def stop_task():
    """
    STOP 버튼용 API.

    Frontend 또는 curl:
    POST /api/task/stop

    app.py:
    → /cobot/controller/stop 호출

    controller:
    → 현재 current_task에 해당하는 /dsr01/{task}/stop 호출
    """
    if not is_logged_in():
        return jsonify({
            "status": "error",
            "message": "Unauthorized"
        }), 403

    if ros_node is None:
        return jsonify({
            "status": "fail",
            "message": "ROS bridge node is not initialized"
        }), 500

    success, msg = ros_node.call_controller_sync('STOP')

    return jsonify({
        "status": "success" if success else "fail",
        "message": msg
    }), 200 if success else 400


@app.route('/api/recovery/start', methods=['POST'])
def start_recovery():
    """
    복구 작업 시작 API.

    Frontend 또는 curl:
    POST /api/recovery/start

    app.py:
    → /cobot/controller/recovery/start 호출

    controller:
    → /dsr01/recovery/start 호출
    """
    if not is_logged_in():
        return jsonify({
            "status": "error",
            "message": "Unauthorized"
        }), 403

    if ros_node is None:
        return jsonify({
            "status": "fail",
            "message": "ROS bridge node is not initialized"
        }), 500

    success, msg = ros_node.call_controller_sync('RECOVERY')

    return jsonify({
        "status": "success" if success else "fail",
        "message": msg
    }), 200 if success else 400


@app.route('/api/system/state', methods=['GET'])
def get_system_state():
    """
    Controller 상태 조회 API.

    Frontend는 나중에 이 API를 polling하면 된다.
    지금은 curl로 테스트 가능하다.

    GET /api/system/state
    """
    if not is_logged_in():
        return jsonify({
            "status": "error",
            "message": "Unauthorized"
        }), 403

    if ros_node is None:
        return jsonify({
            "status": "fail",
            "message": "ROS bridge node is not initialized",
            "state": "UNKNOWN"
        }), 500

    success, msg = ros_node.call_controller_sync('STATE')

    # 현재 controller/state가 Trigger이므로 message 문자열만 받을 수 있음.
    # 추후 커스텀 srv로 바꾸면 state/current_task/stopped_task를 필드로 분리 가능.
    parsed_state = parse_controller_state_message(msg)

    return jsonify({
        "status": "success" if success else "fail",
        "raw_message": msg,
        **parsed_state
    }), 200 if success else 400


def parse_controller_state_message(message):
    """
    controller/state 응답 message를 JSON으로 쓰기 좋게 간단 파싱한다.

    권장 controller message 형식:
    state=TASK_RUNNING, current_task=SEASONING, stopped_task=None,
    robot_busy=True, last_error=, message=...
    """
    result = {
        "state": "UNKNOWN",
        "current_task": None,
        "stopped_task": None,
        "robot_busy": False,
        "last_error": "",
        "message": message
    }

    if not message:
        return result

    try:
        parts = [p.strip() for p in message.split(",")]

        for part in parts:
            if "=" not in part:
                continue

            key, value = part.split("=", 1)
            key = key.strip()
            value = value.strip()

            if key == "state":
                result["state"] = value

            elif key == "current_task":
                result["current_task"] = None if value in ["None", "null", ""] else value

            elif key == "stopped_task":
                result["stopped_task"] = None if value in ["None", "null", ""] else value

            elif key == "robot_busy":
                result["robot_busy"] = value.lower() == "true"

            elif key == "last_error":
                result["last_error"] = value

            elif key == "message":
                result["message"] = value

    except Exception:
        # 파싱 실패 시 raw message는 그대로 유지
        pass

    return result


@app.route('/api/log', methods=['POST', 'OPTIONS'])
def add_log():
    if request.method == 'OPTIONS':
        return '', 200

    data = request.json

    if not data:
        return jsonify({
            "status": "error",
            "message": "No request data"
        }), 400

    new_log = RobotLog(
        task_id=data['task_id'],
        log_level=data['log_level'],
        message=data['message']
    )
    db.session.add(new_log)
    db.session.commit()

    return jsonify({"status": "log_saved"})


@app.route('/api/task/end', methods=['POST'])
def end_task():
    """
    기존 프론트와 호환용으로 유지.

    새 구조에서는 controller state 기반으로 추후 자동 갱신하는 방식이 더 좋다.
    일단 기존 Dashboard.jsx가 이 API를 호출할 수 있으므로 남겨둔다.
    """
    data = request.json

    if not data:
        return jsonify({
            "status": "error",
            "message": "No request data"
        }), 400

    task = Task.query.get(data['task_id'])

    if task:
        task.end_time = datetime.now()
        task.status = data['status']
        db.session.commit()

    return jsonify({"status": "success"})


@app.route('/api/job/end', methods=['POST'])
def end_job():
    data = request.json

    if not data:
        return jsonify({
            "status": "error",
            "message": "No request data"
        }), 400

    job = Job.query.get(data['job_id'])

    if job:
        job.end_time = datetime.now()
        job.final_status = data['status']
        db.session.commit()

    return jsonify({"status": "success"})


@app.route('/api/history', methods=['GET'])
def get_history():
    if not is_logged_in():
        return jsonify({"status": "error"}), 403

    jobs = Job.query.all()
    history = []

    for job in jobs:
        job_data = {
            "job_id": job.job_id,
            "start_time": job.start_time.strftime("%Y-%m-%d %H:%M:%S"),
            "end_time": job.end_time.strftime("%H:%M:%S") if job.end_time else "-",
            "final_status": job.final_status,
            "tasks": []
        }

        for t in job.tasks:
            job_data["tasks"].append({
                "task_id": t.task_id,
                "task_name": t.task_name,
                "status": t.status,
                "start_time": t.start_time.strftime("%H:%M:%S") if t.start_time else "-",
                "end_time": t.end_time.strftime("%H:%M:%S") if t.end_time else "-",
                "logs": [
                    {
                        "level": l.log_level,
                        "msg": l.message,
                        "time": l.created_at.strftime("%H:%M:%S")
                    }
                    for l in t.logs
                ]
            })

        history.append(job_data)

    return jsonify(history)


# ==========================================================
# ROS spin thread
# ==========================================================
def ros_spin_thread():
    rclpy.spin(ros_node)


# ==========================================================
# main
# ==========================================================
def main(args=None):
    global ros_node

    rclpy.init(args=args)
    ros_node = RobotBridgeNode()

    spin_thread = threading.Thread(
        target=ros_spin_thread,
        daemon=True
    )
    spin_thread.start()

    with app.app_context():
        db.create_all()

        # 테스트용 관리자 계정 생성
        if not User.query.filter_by(username='admin').first():
            admin = User(
                username='admin',
                password_hash=generate_password_hash('1234'),
                role='admin'
            )
            db.session.add(admin)
            db.session.commit()

    try:
        app.run(
            host='0.0.0.0',
            port=5000,
            debug=True,
            use_reloader=False
        )

    finally:
        if ros_node is not None:
            ros_node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()