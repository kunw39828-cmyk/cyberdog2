#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from protocol.srv import FsMachine
import time

class StateMachineController(Node):
    def __init__(self):
        super().__init__('state_machine_controller')
        
        # 创建服务客户端
        self.client = self.create_client(
            FsMachine, 
            'motion_managermachine_service'
        )
        
        # 等待服务可用
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待状态机服务...')

    def set_state(self, target_state):
        """设置状态机状态"""
        request = FsMachine.Request()
        request.target_state = target_state
        
        self.get_logger().info(f'正在将状态机切换到: {target_state}')
        
        try:
            response = self.client.call_async(request)
            return response
        except Exception as e:
            self.get_logger().error(f'设置状态失败: {str(e)}')
            return None

def main():
    rclpy.init()
    controller = StateMachineController()
    
    try:
        # 激活状态机
        response = controller.set_state('Active')
        if response:
            controller.get_logger().info('状态机激活成功')
        else:
            controller.get_logger().error('状态机激活失败')
            
    except Exception as e:
        controller.get_logger().error(f'发生错误: {str(e)}')
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()