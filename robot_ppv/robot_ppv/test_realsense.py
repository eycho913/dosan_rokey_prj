import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
import time

class MockVisionServer(Node):
    def __init__(self):
        super().__init__('mock_vision_server_node')
        
        # /vision_inspect 서비스 생성 (robot_control이 호출할 서비스)
        self.srv = self.create_service(Trigger, '/vision_inspect', self.inspect_callback)
        
        self.capture_count = 0
        
        self.get_logger().info('🚀 가짜(Mock) 비전 노드 시작됨 (Firebase 연동 X)')
        self.get_logger().info('   /vision_inspect 요청을 대기합니다... (기존 DB 좌표 사용)')

    def inspect_callback(self, request, response):
        self.capture_count += 1
        
        # 5방향 체크가 끝나면 다음 전체 체크를 위해 1로 초기화
        if self.capture_count > 5:
            self.capture_count = 1 
            
        self.get_logger().info(f'📸 [작업대 {self.capture_count}] 로봇으로부터 스캔 요청 수신! (1.5초 대기...)')
        
        # 실제 카메라가 스캔하고 처리하는 것처럼 약간의 지연 시간(Delay) 부여
        time.sleep(1.5) 
        
        self.get_logger().info(f'✅ [작업대 {self.capture_count}] 스캔 완료 처리. 로봇에게 성공(True) 응답 반환!\n')

        # 제어 노드에게 성공(True) 응답 반환 (DB 건드리지 않음)
        response.success = True
        response.message = f"Mock inspection for Workspace {self.capture_count} completed."
        
        return response

def main(args=None):
    rclpy.init(args=args)
    node = MockVisionServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('사용자에 의해 노드가 종료됩니다.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()