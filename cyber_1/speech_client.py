#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from protocol.srv import AudioTextPlay


class SpeechClient(Node):
    def __init__(self):
        super().__init__('speech_client_node')
        # 创建客户端，指定服务类型和完整服务名
        self.client = self.create_client(AudioTextPlay, '/mi_desktop_48_b0_2d_7b_02_ee/speech_text_play')
        #self.client = self.create_client(AudioTextPlay, 'speech_play_extend_srv')

        # 等待服务可用
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('服务 /mi_desktop_48_b0_2d_7b_02_f3/speech_text_play 未就绪，等待中...')

        self.get_logger().info('服务已连接，准备发送请求。')

    def send_request(self, module_name, text, is_online=True):
        """
        发送语音播放请求
        :param module_name: 请求模块名称（字符串）
        :param text: 要播放的文本内容（字符串）
        :param is_online: 是否使用在线 TTS（True=在线，False=播放离线音频）
        """
        request = AudioTextPlay.Request()
        request.module_name = module_name
        request.is_online = is_online
        request.speech.module_name = ''  # 离线播放用，这里留空
        request.speech.play_id = 0       # 离线播放ID，这里无效
        request.text = text

        # 异步调用服务
        future = self.client.call_async(request)
        return future


def main(args=None):
    rclpy.init(args=args)

    # 创建客户端节点
    client_node = SpeechClient()

    # 发送请求示例
    future = client_node.send_request(
        module_name='user_client',
        text='已经到达A区',
        is_online=True
    )

    try:
        # 等待结果返回（可选：也可用回调方式）
        rclpy.spin_until_future_complete(client_node, future)
        response = future.result()
        if response.status == 0:
            client_node.get_logger().info('语音播放成功完成。')
        else:
            client_node.get_logger().error('语音播放失败，状态码: %d' % response.status)

    except Exception as e:
        client_node.get_logger().error('服务调用失败: %r' % (e,))

    # 销毁节点并关闭
    client_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()