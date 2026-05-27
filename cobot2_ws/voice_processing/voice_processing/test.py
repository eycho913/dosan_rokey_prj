import rclpy
from rclpy.node import Node
from od_msg.srv import SrvDepthPosition # 팀의 커스텀 인터페이스

class MockObjectDetection(Node):
    def __init__(self):
        super().__init__('mock_object_detection')
        # 진짜 YOLO 노드와 똑같은 이름(/get_3d_position)으로 서비스 서버를 엽니다.
        self.srv = self.create_service(SrvDepthPosition, '/get_3d_position', self.get_position_callback)
        self.get_logger().info('🟢 [Mock Server] 가짜 비전 노드가 켜졌습니다. 통신 대기 중...')

    def get_position_callback(self, request, response):
        # 1. Host에서 날아온 데이터를 따옴표로 감싸서 아주 정확하게 출력합니다!
        self.get_logger().info(f"==================================================")
        self.get_logger().info(f"📥 [수신 완료] Host가 보낸 타겟 단어: '{request.target}'")
        self.get_logger().info(f"==================================================")

        # 2. 로봇을 움직일 가짜 좌표(X, Y, Z)를 아무거나 넣어서 돌려줍니다.
        # (만약 커스텀 메시지가 float array 형식이라면 이렇게 넣습니다)
        response.depth_position = [100.0, 200.0, 300.0] 
        
        self.get_logger().info(f"📤 [송신 완료] 가짜 좌표 {response.depth_position} 를 Host로 돌려보냅니다.")
        return response

def main(args=None):
    rclpy.init(args=args)
    node = MockObjectDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
