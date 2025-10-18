#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from protocol.msg import MotionServoCmd
import math
import time
from msgs_lane.srv import Qrcode

class DogMotionControl(Node):
    def __init__(self):
        super().__init__('dog_motion_control')
        
      
        self.motion_pub = self.create_publisher(
            MotionServoCmd, 
            'motion_servo_cmd', 
            10
        )
        
        self.get_logger().info('Dog motion control node started')
        
    def create_motion_msg(self, vel_x=0.0, vel_y=0.0, vel_yaw=0.0):
        """创建运动指令消息"""
        msg = MotionServoCmd()
        msg.motion_id = 308  
        msg.value = 2        
        msg.cmd_type = 1     
        msg.cmd_source = 2   
        
       
        msg.vel_des = [vel_x, vel_y, vel_yaw]
        msg.rpy_des = [0.0] * 3
        msg.pos_des = [0.0] * 3
        msg.acc_des = [0.0] * 3
        msg.ctrl_point = [0.0] * 3
        msg.foot_pose = [0.0] * 3
        msg.step_height = [0.05, 0.05]
        
        return msg

    def stand_up(self):
        """执行站立动作"""
        try:
            msg = MotionServoCmd()
            msg.motion_id = 304  
            msg.value = 2        
            msg.cmd_type = 1     
            msg.cmd_source = 2   
            
           
            msg.vel_des = [0.0] * 3
            msg.rpy_des = [0.0] * 3
            msg.pos_des = [0.0] * 3
            msg.acc_des = [0.0] * 3
            msg.ctrl_point = [0.0] * 3
            msg.foot_pose = [0.0] * 3
            msg.step_height = [0.05, 0.05]
            
            
            self.get_logger().info('Executing stand up...')
            msg = self.create_motion_msg()
            self.motion_pub.publish(msg)
            time.sleep(2.3) 
            
            self.get_logger().info('Stand up completed')
            
        except Exception as e:
            self.get_logger().error(f'Error during stand up: {str(e)}')
        
    def move_forward(self, distance, speed=0.8):
        """向前移动指定距离"""
        start_time = self.get_clock().now()
        duration = distance / speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_x=speed)
            self.motion_pub.publish(msg)
            time.sleep(0.1) 
            
        
        self.stop()
    
    def move_backward(self, distance, speed=0.5):
        """向后移动指定距离"""
        start_time = self.get_clock().now()
        duration = distance / speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_x=-speed) 
            self.motion_pub.publish(msg)
            time.sleep(0.1) 
            
       
        self.stop()
    
    def move_left(self, distance, speed=0.3):
        """向左平移指定距离"""
        start_time = self.get_clock().now()
        duration = distance / speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_y=speed)  
            self.motion_pub.publish(msg)
            time.sleep(0.1)  
            
        
        self.stop()

    def move_right(self, distance, speed=0.3):
        """向右平移指定距离"""
        start_time = self.get_clock().now()
        duration = distance / speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_y=-speed)  
            self.motion_pub.publish(msg)
            time.sleep(0.1) 
            
       
        self.stop()
        
    def turn_right(self, angle, angular_speed=1.0):
        """右转指定角度（弧度）"""
        start_time = self.get_clock().now()
        duration = abs(angle) / angular_speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_yaw=-angular_speed)  
            self.motion_pub.publish(msg)
            time.sleep(0.1)
            
        
        self.stop()


            
    def turn_left(self, angle, angular_speed=1.0):
        start_time = self.get_clock().now()
        duration = abs(angle) / angular_speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_yaw=angular_speed)  
            self.motion_pub.publish(msg)
            time.sleep(0.1)
            
        
        self.stop()
        
    def stop(self):
        """停止运动"""
        msg = self.create_motion_msg()  
        self.motion_pub.publish(msg)
        time.sleep(0.5)  
        
    def execute_motion_sequence(self):
        """执行运动序列"""
        try:
           
            self.stand_up()
            time.sleep(2.8)  






            self.get_logger().info('Moving forward 50cm...')
            self.move_forward(1.8)  



            time.sleep(1.8) 

            
           
            self.get_logger().info('Turning right 90 degrees...')
            self.turn_right(1.18*math.pi) 

            time.sleep(3.0)  
            


            
            self.get_logger().info('Moving forward 100cm...')
            self.move_forward(2.0)  

            time.sleep(3.0)  
            
            self.get_logger().info('Motion sequence completed!')


            
            self.get_logger().info('Motion sequence completed!')

            self.qr_client = self.create_client(Qrcode, 'Qrcode')
            
            
            if not self.qr_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().error('QR码服务不可用')
                return

            self.get_logger().info('等待扫描QR码...')
            request = Qrcode.Request()
            future = self.qr_client.call_async(request)
            
            
            rclpy.spin_until_future_complete(self, future)
            response = future.result()
            
            if response.success:
                self.get_logger().info(f'检测到QR码: {response.content}')
                
                if response.content == 'A-1':
                    self.get_logger().info('执行左转序列...')
                    self.turn_left(0.2*math.pi)
                    time.sleep(2.0)
                    
                    self.move_forward(2.0)
                    time.sleep(2.5)

                elif response.content == 'A-2':
                    self.get_logger().info('执行右转序列...')
                    self.turn_right(0.34*math.pi)
                    time.sleep(2.0)
                
                    self.move_forward(2.8)
                    time.sleep(1.8)

                    self.turn_left(0.4*math.pi)

                    self.move_right(0.6)
                    time.sleep(0.6)

                    self.move_backward(2.0, 0.8)
                    time.sleep(1.8)
                
                else:
                    self.get_logger().warn(f'未知的QR码内容: {response.content}')
                    return
                
            else:
                self.get_logger().error('QR码扫描失败')
                return



            
        except Exception as e:
            self.get_logger().error(f'Error during motion sequence: {str(e)}')
            self.stop()

def main(args=None):
    rclpy.init(args=args)
    node = DogMotionControl()
    
    try:
        
        time.sleep(1.0)
        
       
        node.execute_motion_sequence()
        
    except KeyboardInterrupt:
        node.get_logger().info('Node stopped by user')
    except Exception as e:
        node.get_logger().error(f'Unexpected error: {str(e)}')
    finally:
      
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()