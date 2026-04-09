#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from lane_detection.dognavigation import MultiGoalNavigator, NavigationState
from lane_detection.dogmotion import DogMotionControl
from lane_detection.green_arrow_detector_client import GreenArrowDetectorClient
from msgs_lane.srv import Qrcode
import math
import time
import subprocess
import os
import signal
import asyncio
from typing import List, Dict, Optional, Any

class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        self.navigator = None
        self.dogmotion = None
        self.arrow = None
        self._is_running = False
        
        try:
            # 初始化导航节点
            self.get_logger().info('正在初始化导航节点...')
            self.navigator = MultiGoalNavigator()
            if not self.navigator:
                raise RuntimeError('导航节点初始化失败')
            self.get_logger().info('导航节点初始化成功')
            
            # 初始化运动控制节点
            self.get_logger().info('正在初始化运动控制节点...')
            self.dogmotion = DogMotionControl()
            if not self.dogmotion:
                raise RuntimeError('运动控制节点初始化失败')
            self.get_logger().info('运动控制节点初始化成功')
            
            # 初始化箭头检测节点
            self.get_logger().info('正在初始化箭头检测节点...')
            self.arrow = GreenArrowDetectorClient()
            if not self.arrow:
                raise RuntimeError('箭头检测节点初始化失败')
            self.get_logger().info('箭头检测节点初始化成功')
            
        except Exception as e:
            self.get_logger().error(f'节点初始化失败: {str(e)}')
            self.cleanup()
            raise

    def is_running(self) -> bool:
        """检查任务是否正在运行"""
        return self._is_running

    def stop(self):
        """停止当前任务"""
        self._is_running = False
        if self.navigator:
            self.navigator.stop_navigation()
        self.get_logger().info('任务已停止')

    async def do_navigation(self, waypoints: List[Dict[str, float]], executor: SingleThreadedExecutor) -> bool:
        """执行导航任务"""
        if not self.navigator:
            raise RuntimeError('导航节点未初始化')
            
        self.get_logger().info('开始导航任务...')
        try:
            self.navigator.set_waypoints(waypoints)
            self.navigator.set_max_retries(3)
            self.navigator.set_wait_time(2.0)
            self.navigator.start_navigation()
            
            while self._is_running and not self.navigator.is_navigation_completed():
                executor.spin_once(timeout_sec=0.1)
                await asyncio.sleep(0.1)
            
            if not self._is_running:
                self.get_logger().warning('导航任务被中断')
                return False
                
            self.get_logger().info('导航任务完成')
            return True
            
        except Exception as e:
            self.get_logger().error(f'导航任务出错: {str(e)}')
            return False

    async def do_action(self, action_type: str, params: Optional[Dict[str, Any]] = None, executor: Optional[SingleThreadedExecutor] = None) -> bool:
        """执行动作任务"""
        if not self.dogmotion:
            raise RuntimeError('运动控制节点未初始化')
            
        self.get_logger().info(f'开始执行{action_type}动作...')
        try:
            if action_type == 'stand_up':
                self.dogmotion.stand_up()
            elif action_type == 'move_backward':
                distance = params.get('distance', 25) if params else 25
                duration = params.get('duration', 28) if params else 28
                self.dogmotion.move_backward(distance)
            elif action_type == 'move_forward':
                distance = params.get('distance', 1.8) if params else 1.8
                self.dogmotion.move_forward(distance)

            elif action_type == 'turn_right':
                angle = params.get('angle', math.pi/2) if params else math.pi/2
                self.dogmotion.turn_right(angle)

            elif action_type == 'turn_left':
                angle = params.get('angle', math.pi/2) if params else math.pi/2
                self.dogmotion.turn_left(angle)

            elif action_type == 'move_right':
                distance = params.get('distance', 0.6) if params else 0.6
                speed = params.get('speed', 0.3) if params else 0.3
                self.dogmotion.move_right(distance, speed)

            elif action_type == 'move_left':
                distance = params.get('distance', 0.6) if params else 0.6
                speed = params.get('speed', 0.3) if params else 0.3
                self.dogmotion.move_left(distance, speed)

            elif action_type == 'jump_forward':
                self.dogmotion.jump_forward()

            elif action_type == 'jump_backward':
                self.dogmotion.jump_backward()

            elif action_type == 'jump_left':
                self.dogmotion.jump_left()

            elif action_type == 'jump_right':
                self.dogmotion.jump_right()

            elif action_type == 'stop':
                self.dogmotion.stop()

            else:
                raise ValueError(f'未知的动作类型: {action_type}')
                
            self.get_logger().info('动作任务完成')
            return True
            
        except Exception as e:
            self.get_logger().error(f'动作任务出错: {str(e)}')
            return False

    async def do_detection(self, executor: SingleThreadedExecutor) -> List[Dict[str, float]]:
        """执行检测任务"""
        if not self.arrow:
            raise RuntimeError('箭头检测节点未初始化')
            
        self.get_logger().info('开始检测任务...')
        try:
            max_wait_time = 10.0
            start_time = time.time()
            arrowpoints = None
            
            while self._is_running and time.time() - start_time < max_wait_time:
                arrowpoints = self.arrow.waypoints
                if arrowpoints:
                    break
                self.get_logger().info('等待箭头检测结果...')
                executor.spin_once(timeout_sec=0.1)
                await asyncio.sleep(0.5)
            
            if not self._is_running:
                self.get_logger().warning('检测任务被中断')
                return []
            
            if not arrowpoints:
                self.get_logger().info('未检测到箭头，使用默认路径点')
                arrowpoints = [{
                    'x': -5.42,
                    'y': 1.99,
                    'yaw': 1.5727 - 0.582*math.pi
                }]
            
            self.get_logger().info('检测任务完成')
            return arrowpoints
            
        except Exception as e:
            self.get_logger().error(f'检测任务出错: {str(e)}')
            return []

    async def run_sequence(self, executor: SingleThreadedExecutor) -> bool:
        """执行任务序列"""
        if not all([self.navigator, self.dogmotion, self.arrow]):
            raise RuntimeError('部分节点未初始化，无法执行任务序列')
            
        self._is_running = True
        success = True

        
        try:

            qr_waypoint = [
                {'x': 0.0,'y': 0.55,'yaw': 1.5727 -0.2*math.pi},
                {
                'x': 1.18,
                'y': 0.77,
                'yaw': 1.5727 - 0.583*math.pi
            }]
            if not await self.do_navigation(qr_waypoint, executor):
                return False
            await asyncio.sleep(2.0)  # 等待导航完成



            # 创建QR码服务客户端
            self.qr_client = self.create_client(Qrcode, 'Qrcode')
            
            # 等待服务可用
            # if not self.qr_client.wait_for_service(timeout_sec=1.0):
            #     self.get_logger().error('QR码服务不可用')
            #     return False

            self.get_logger().info('等待扫描QR码...')
            request = Qrcode.Request()
            future = self.qr_client.call_async(request)
            
            # 等待服务响应
            # rclpy.spin_until_future_complete(self, future)
            response = future.result()
            
            # if response.success:
            #     self.get_logger().info(f'检测到QR码: {response.content}')
                
            # if response.content == 'A-1':
            #     # 左转序列
            #     self.get_logger().info('导航到指定位置...')
            #     next_waypoint = [{
            #         'x': 1.24,
            #         'y': 1.66,
            #         'yaw': 1.5727 - 0.583*math.pi
            #     }]
            #     if not await self.do_navigation(next_waypoint, executor):
            #         return False
            #     await asyncio.sleep(2.0)  # 等待导航完成



            # else:
                # 右转序列
            self.get_logger().info('导航到指定位置...')
            next_waypoint = [
                {'x': 2.25,'y': -0.39,'yaw': 1.5727 + 0.42*math.pi},
                {'x': 1.0,'y': -0.40,'yaw': 1.5727 - 0.583*math.pi},
                {'x': 2.25,'y': -0.39,'yaw': 1.5727 + 0.2*math.pi},
                {'x': 1.1,'y': 0.6,'yaw': 1.5727 +0.42*math.pi},

                # {'x': -0.57,'y': 1.86,'yaw': 1.5727 - 0.583*math.pi},
                {'x': -0.2,'y': 0.55,'yaw': 1.5727 +0.05*math.pi}
            ]
            if not await self.do_navigation(next_waypoint, executor):
                return False
            await asyncio.sleep(10.0)  # 等待导航完成


            # self.get_logger().info('导航到指定位置...')
            # waypoint1 = [
                
            #     {'x': -0.57,'y': 1.86,'yaw': 1.5727 - 0.583*math.pi},

            # ]
            # if not await self.do_navigation(next_waypoint, executor):
            #     return False
            # await asyncio.sleep(10.0)  # 等待导航完成
            

            # 第一阶段：弯道导航

        
            # 第一阶段：弯道导航
            waypoints_curve = [
                {'x': -0.545, 'y': 1.86, 'yaw': 1.5727 + 0.25*math.pi},
                {'x': -0.98, 'y': 2.35, 'yaw': 1.5727 + 0.41*math.pi},
                {'x': -1.70, 'y': 1.39, 'yaw': 1.5727 + 0.96*math.pi},
                {'x': -1.4, 'y': 0.78, 'yaw': 1.5727 + 1.12*math.pi},
                {'x': -0.94, 'y': 0.065, 'yaw': 1.5727 + 0.855*math.pi},
                {'x': -2.1, 'y': -0.19, 'yaw': 1.5727 + 0.42*math.pi},
                {'x': -2.654, 'y': 0.06, 'yaw': 1.52+0.2*math.pi},
                {'x': -2.345, 'y': 0.81, 'yaw': 1.52-0.05*math.pi},

                {'x': -2.15, 'y': 1.56, 'yaw': 1.52+ 0.21*math.pi},
                {'x': -3.05, 'y': 2.0, 'yaw': 1.5727 + 0.41*math.pi},
                {'x': -3.62, 'y': 1.655, 'yaw': 1.5727 + 0.62*math.pi},
                {'x': -3.75, 'y': 0.72, 'yaw': 1.5727 + 1.06*math.pi},
                # (-3.86, 0.88)
                {'x': -3.92, 'y': 0.51, 'yaw': 1.5727 + 0.955*math.pi},

                # (-3.93, 0.80)
                {'x': -4.89, 'y': 0.52, 'yaw': 1.5727 + 0.4*math.pi},
            ]
            if not await self.do_navigation(waypoints_curve, executor):
                return False

            # 第二阶段：检测和导航
            arrowpoints = await self.do_detection(executor)
            if not arrowpoints:
                return False
            if not await self.do_navigation(arrowpoints, executor):
                return False

            # 第三阶段：倒走
            if not await self.do_action('move_backward', {'distance': 27, 'duration': 28}, executor):
                return False

            # 第四阶段：楼梯导航
            waypoints_stairs = [
                {'x': -15.2, 'y': 1.72, 'yaw': 1.5-1.1*math.pi},
                {'x': -15.2, 'y': -0.24, 'yaw': 1.5727 -1.1*math.pi},
                {'x': -16.1, 'y': -0.25, 'yaw': 1.5727 -0.59*math.pi},
                {'x': -12.2, 'y': -0.32, 'yaw': 1.5727 -0.59*math.pi},
            ]
            if not await self.do_navigation(waypoints_stairs, executor):
                return False

            # 第五阶段：返回尾部
            way_to_tail = [
                # pre:0.489
                {'x': -11.2, 'y': -0.32, 'yaw': 1.5727 + 0.51*math.pi},

            ]
            if not await self.do_navigation(way_to_tail, executor):
                return False

            # 第六阶段：最后倒走
            if not await self.do_action('move_backward', {'distance': 26, 'duration': 21}, executor):
                return False

            waypoints_back = [
                {'x': -4.89, 'y': 0.52, 'yaw': 1.5727 - 0.6*math.pi},
                {'x': -3.92, 'y': 0.51, 'yaw': 1.5727 - 0.055*math.pi},
                {'x': -3.75, 'y': 0.72, 'yaw': 1.5727 + 0.06*math.pi},
                # (-3.86, 0.88)
                {'x': -3.62, 'y': 1.655, 'yaw': 1.5727 -0.38*math.pi},
                {'x': -3.05, 'y': 2.0, 'yaw': 1.5727 -0.59*math.pi},
                {'x': -2.15, 'y': 1.56, 'yaw': 1.52-0.79*math.pi},
                {'x': -2.345, 'y': 0.81, 'yaw': 1.52+0.95*math.pi},
                {'x': -2.654, 'y': 0.06, 'yaw': 1.52-0.8*math.pi},
                {'x': -2.1, 'y': -0.19, 'yaw': 1.5727 -0.58*math.pi},
                {'x': -1.4, 'y': 0.78, 'yaw': 1.5727 + 0.12*math.pi},
                {'x': -0.94, 'y': 0.065, 'yaw': 1.5727 -0.145*math.pi},
                {'x': -1.70, 'y': 1.39, 'yaw': 1.5727 -0.04*math.pi},
                {'x': -0.98, 'y': 2.35, 'yaw': 1.5727 -0.59*math.pi},

                {'x': -0.545, 'y': 1.86, 'yaw': 1.5727 -0.75*math.pi},












                # (-3.93, 0.80)

            ]
            if not await self.do_navigation(waypoints_back, executor):
                return False

            

            return True

        except Exception as e:
            self.get_logger().error(f'任务执行出错: {str(e)}')
            return False
        finally:
            self._is_running = False
            self.cleanup()

    def cleanup(self):
        """清理资源"""
        try:
            if self.navigator:
                self.navigator.destroy_node()
            if self.dogmotion:
                self.dogmotion.destroy_node()
            if self.arrow:
                self.arrow.destroy_node()
        except Exception as e:
            self.get_logger().error(f'清理资源时出错: {str(e)}')

def main():
    rclpy.init()
    executor = None
    task_node = None
    
    try:
        # 创建执行器
        executor = SingleThreadedExecutor()
        
        # 创建任务管理器
        task_node = TaskManager()
        
        # 添加所有节点到执行器
        executor.add_node(task_node.navigator)
        executor.add_node(task_node.dogmotion)
        executor.add_node(task_node.arrow)
        
        # 运行任务序列
        loop = asyncio.get_event_loop()
        success = loop.run_until_complete(task_node.run_sequence(executor))
        
        if success:
            print("所有任务执行完成")
        else:
            print("任务执行失败")
            
    except KeyboardInterrupt:
        print("任务被用户中断")
        if task_node:
            task_node.stop()
    except Exception as e:
        print(f"发生错误: {str(e)}")
    finally:
        if executor:
            executor.shutdown()
        rclpy.shutdown()
        if 'loop' in locals():
            loop.close()

if __name__ == '__main__':
    main()