import rclpy
from lane_detection.dognavigation import MultiGoalNavigator, NavigationState
from lane_detection.dogmotion import DogMotionControl
from lane_detection.green_arrow_detector_client import GreenArrowDetectorClient
from lane_detection.dog_control import DogNavigationControl
import math
import time
import subprocess
import os
import signal


def cleanup_and_shutdown():
    """清理并关闭节点"""
    ps_cmd = "ps aux | grep dog_control"
    result = subprocess.run(ps_cmd, shell=True, capture_output=True, text=True)
    
    pid_to_kill = None
    for line in result.stdout.split('\n'):
        if 'node:=dog_control' in line and 'grep' not in line and line.strip():
            try:
                pid = int(line.split()[1])
                pid_to_kill = pid
                # self.get_logger().info(f'找到进程 PID: {pid}, 命令: {line}')
                break
            except (IndexError, ValueError) as e:
                # self.get_logger().warn(f'解析进程信息时出错: {str(e)}')
                continue
    
    if pid_to_kill is not None:
        # self.get_logger().info(f'正在终止进程 PID: {pid_to_kill}')
        os.kill(pid_to_kill, signal.SIGTERM)
        time.sleep(0.5)
        # self.get_logger().info('已终止进程')


def run_dog_control_node():
    """执行ros2 run命令启动dog_control节点"""
    try:
                # 构建命令
        cmd = "ros2 run lane_detection dog_control"
        
        # 执行命令
        process = subprocess.Popen(
            cmd,
            shell=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True
        )
        
        # 等待进程完成
        stdout, stderr = process.communicate()
        
        # 检查返回值
        if process.returncode == 0:
            print("节点启动成功")
            return True
        else:
            print(f"节点启动失败: {stderr}")
            return False
            
    except Exception as e:
        print(f"执行命令时发生错误: {str(e)}")
        return False



def main():
    rclpy.init()
    
    # 创建导航节点
    navigator = MultiGoalNavigator()
    dogmotion = DogMotionControl()
    arrow = GreenArrowDetectorClient()
    dogcontrol = DogNavigationControl()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(navigator)

    
    # 弯道导航参数
    waypoints = [
            {'x': -0.57, 'y': 1.86, 'yaw': 1.5727 + 0.3*math.pi},
            {'x': -0.97, 'y': 2.05, 'yaw': 1.5727 + 0.41*math.pi},
            {'x': -1.69, 'y': 1.38, 'yaw': 1.5727 + 0.96*math.pi},  # 第一个目标点
            {'x': -1.44, 'y': 0.78, 'yaw': 1.5727 + 1.21*math.pi},  # 第一个目标点
            {'x': -1.23, 'y': 0.07, 'yaw': 1.5727 + 0.9*math.pi},#error
            {'x': -2.1, 'y': -0.435, 'yaw': 1.5727 + 0.41*math.pi},    # 第二个目标点
            
            {'x': -2.32, 'y': 1.01, 'yaw': 1.52-0.05*math.pi},    # 第三个目标点
            {'x': -3.05, 'y': 1.95, 'yaw': 1.5727 + 0.41*math.pi},    # 第4个目标点
            {'x': -4.89, 'y': 0.51, 'yaw': 1.5727 + 0.4*math.pi},    # 第5个目标点
    ]

    navigator.set_waypoints(waypoints)
    navigator.set_max_retries(3)
    navigator.set_wait_time(2.0)
    
    # 开始导航
    navigator.start_navigation()

    try:
        while not navigator.is_navigation_completed():

            executor.spin_once(timeout_sec=0.1)  # 非阻塞轮询
    except KeyboardInterrupt:
        pass




    # 箭头导航参数
    executor.add_node(arrow)
    executor.spin_once(timeout_sec=4)


    arrowpoints = arrow.waypoints
    if arrowpoints ==[]:
        arrowpoints = [{
            'x': -5.42,   # 右转后的x坐标
            'y': 1.99,  # 右转后的y坐标
            'yaw': 1.5727 -0.585*math.pi  # 右转后的朝向
        }]

    navigator.set_waypoints(arrowpoints)
    navigator.start_navigation()
    # rclpy.spin(navigator)
    try:
        while not navigator.is_navigation_completed():

            executor.spin_once(timeout_sec=0.1)  # 非阻塞轮询
    except KeyboardInterrupt:
        pass
    finally:
        navigator.stop_navigation()


    executor.add_node(dogmotion)

    # 倒走
    dogmotion.move_backward(26)  # 0.5米
    time.sleep(28)  # 等待20秒确保完全停止
    executor.spin_once(timeout_sec=0.1)  # 非阻塞轮询
    # 继续导航
    waypoints_stairs = [
        # {'x': -0.93, 'y': 1.97, 'yaw': 1.5727 + 0.41*math.pi},    # 第4个目标点


        {'x': -14.96, 'y': 1.72, 'yaw': 1.5-1.1*math.pi},    # 第三个目标点
        {'x': -14.96, 'y': -0.24, 'yaw': 1.5727 -1.1*math.pi},    # 第4个目标点
        {'x': -15.7, 'y': -0.25, 'yaw': 1.5727 -0.59*math.pi},  # 第一个目标点
        {'x': -12.2, 'y': -0.32, 'yaw': 1.5727 -0.59*math.pi},    # 第二个目标点
        # {'x': -4.89, 'y': 0.51, 'yaw': 1.5727 + 0.4*math.pi},    # 第5个目标点
    ]

    navigator.set_waypoints(waypoints_stairs)
    navigator.start_navigation()

    try:
        while not navigator.is_navigation_completed():
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        navigator.stop_navigation()

    print("end2")



    # 关闭dogcontrol转换器
    # cleanup_and_shutdown()


    # executor.add_node(dogmotion) 
    # dogmotion.jump_forward()
    
    # time.sleep(2.0)  # 等待跳跃完成
    # executor.spin_once(timeout_sec=1)

    # run_dog_control_node()


    executor.add_node(navigator)

    way_to_tail = [
            {'x': -11.2, 'y': -0.32, 'yaw': 1.5727 + 0.4*math.pi},    # 第1个目标点
    ]

    navigator.set_waypoints(away_to_tail)
    navigator.start_navigation()
    # rclpy.spin(navigator)
    try:
        while not navigator.is_navigation_completed():

            executor.spin_once(timeout_sec=0.1)  # 非阻塞轮询
    except KeyboardInterrupt:
        pass
    finally:
        navigator.stop_navigation()

    executor.add_node(dogmotion)
    dogmotion.move_backward(25)
    time.sleep(6.0)
    executor.spin_once(timeout_sec=1)

    run_dog_control_node()







if __name__ == '__main__':
    main()















    
    




if __name__ == '__main__':
    main()
