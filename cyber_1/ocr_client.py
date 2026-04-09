#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from msgs_lane.srv import OcrDetection
import time

class OCRTestClient(Node):
    def __init__(self):
        super().__init__('ocr_test_client')
        
        # 创建OCR服务客户端
        self.ocr_client = self.create_client(OcrDetection, 'OcrDetection')
        
        self.get_logger().info('OCR测试客户端已启动')
        
    def test_ocr(self):
        """测试OCR功能"""
        try:
            # 等待OCR服务可用
            if not self.ocr_client.wait_for_service(timeout_sec=5.0):
                self.get_logger().error('OCR服务不可用，请确保服务已启动')
                return
            
            self.get_logger().info('OCR服务可用，开始测试...')
            
            # 创建请求
            request = OcrDetection.Request()
            
            # 调用服务
            future = self.ocr_client.call_async(request)
            
            # 等待响应
            rclpy.spin_until_future_complete(self, future)
            response = future.result()
            
            if response.success:
                self.get_logger().info(f'OCR识别成功: {response.text}')
                
                # 检查是否符合预期格式
                if response.text in ['A-1', 'A-2']:
                    self.get_logger().info('识别结果符合预期格式')
                else:
                    self.get_logger().warn('识别结果不符合预期格式')
            else:
                self.get_logger().error(f'OCR识别失败: {response.error_msg}')
                
        except Exception as e:
            self.get_logger().error(f'测试过程中发生错误: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = OCRTestClient()
    
    try:
        # 等待一下确保节点完全初始化
        time.sleep(2.0)
        
        # 执行OCR测试
        node.test_ocr()
        
    except KeyboardInterrupt:
        node.get_logger().info('测试被用户中断')
    except Exception as e:
        node.get_logger().error(f'意外错误: {str(e)}')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
