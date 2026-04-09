#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from msgs_lane.srv import OcrDetection
import cv2
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import numpy as np
import pytesseract
import re
import os

class FlexibleOCRService(Node):
    def __init__(self):
        super().__init__('flexible_ocr_service')
        
        # 初始化服务和订阅
        self.srv = self.create_service(
            OcrDetection, 
            'OcrDetection', 
            self.ocr_callback
        )
        
        self.bridge = CvBridge()
        self.latest_image = None

        # 设置QoS
        qos_profile = QoSProfile(depth=1)
        
        # 订阅相机图像
        self.image_sub = self.create_subscription(
            Image,
            '/image_rgb',
            self.image_callback,
            qos_profile
        )

        # 配置Tesseract
        # pytesseract.pytesseract.tesseract_cmd = r'/usr/bin/tesseract'
        
        # 创建调试目录
        self.debug_dir = '/tmp/ocr_debug'
        if not os.path.exists(self.debug_dir):
            os.makedirs(self.debug_dir)
        
        self.get_logger().info('灵活版OCR服务已启动')
        
    def image_callback(self, msg):
        self.latest_image = msg

    def safe_convert_to_gray(self, image):
        """安全地转换为灰度图"""
        try:
            if len(image.shape) == 3:
                # 彩色图像
                if image.shape[2] == 3:
                    return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                elif image.shape[2] == 4:
                    return cv2.cvtColor(image, cv2.COLOR_BGRA2GRAY)
                else:
                    # 其他通道数，取第一个通道
                    return image[:, :, 0]
            else:
                # 已经是灰度图
                return image
        except Exception as e:
            self.get_logger().error(f'灰度转换失败: {str(e)}')
            # 如果转换失败，尝试直接返回
            return image

    def preprocess_image_flexible(self, image):
        """灵活的图像预处理"""
        try:
            # 安全转换为灰度图
            gray = self.safe_convert_to_gray(image)
            
            # 应用高斯模糊减少噪声
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)
            
            # 应用CLAHE（对比度限制自适应直方图均衡化）
            clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
            enhanced = clahe.apply(blurred)
            
            # 应用自适应阈值
            thresh = cv2.adaptiveThreshold(
                enhanced, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 11, 2
            )
            
            # 形态学操作去除小噪点
            kernel = np.ones((2, 2), np.uint8)
            cleaned = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)
            
            # 应用开运算去除小噪点
            kernel_open = np.ones((1, 1), np.uint8)
            cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, kernel_open)
            
            return cleaned
        except Exception as e:
            self.get_logger().error(f'预处理失败: {str(e)}')
            return image

    def extract_text_regions_flexible(self, image):
        """灵活的文本区域提取"""
        try:
            # 检查图像通道数
            if len(image.shape) == 3:
                # 彩色图像，转换为灰度图
                gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            else:
                # 已经是灰度图
                gray = image
            
            # 使用MSER检测文本区域
            mser = cv2.MSER_create()
            regions, _ = mser.detectRegions(gray)
            
            # 创建掩码
            mask = np.zeros_like(gray)
            for region in regions:
                hull = cv2.convexHull(region.reshape(-1, 1, 2))
                cv2.fillPoly(mask, [hull], 255)
            
            # 找到轮廓
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            text_regions = []
            for contour in contours:
                # 过滤太小的区域
                if cv2.contourArea(contour) > 500:  # 降低阈值以检测更多区域
                    x, y, w, h = cv2.boundingRect(contour)
                    
                    # 过滤太细长的区域（可能是噪声）
                    aspect_ratio = w / h if h > 0 else 0
                    if 0.1 < aspect_ratio < 10:  # 合理的宽高比
                        # 添加边距
                        margin = 30  # 增加边距
                        x = max(0, x - margin)
                        y = max(0, y - margin)
                        w = min(image.shape[1] - x, w + 2*margin)
                        h = min(image.shape[0] - y, h + 2*margin)
                        text_regions.append((x, y, w, h))
            
            return text_regions
        except Exception as e:
            self.get_logger().error(f'文本区域提取失败: {str(e)}')
            return []

    def enlarge_text_region_flexible(self, image, region, scale_factor=3.0, region_type='upper_half'):
        """灵活的文本区域放大 - 支持多种放大方式"""
        x, y, w, h = region
        
        # 计算放大后的区域
        center_x = x + w // 2
        center_y = y + h // 2
        
        new_w = int(w * scale_factor)
        new_h = int(h * scale_factor)
        
        # 确保放大后的区域不超出图像边界
        new_x = max(0, center_x - new_w // 2)
        new_y = max(0, center_y - new_h // 2)
        new_w = min(image.shape[1] - new_x, new_w)
        new_h = min(image.shape[0] - new_y, new_h)
        
        # 提取放大后的区域
        enlarged_region = image[new_y:new_y+new_h, new_x:new_x+new_w]
        
        # 根据指定类型选择要保留的部分
        if region_type == 'upper_half':
            # 只保留上半部分
            half_height = enlarged_region.shape[0] // 2
            selected_region = enlarged_region[0:half_height, :]
            selected_height = half_height
        elif region_type == 'lower_half':
            # 只保留下半部分
            half_height = enlarged_region.shape[0] // 2
            selected_region = enlarged_region[half_height:, :]
            selected_height = half_height
        elif region_type == 'left_half':
            # 只保留左半部分
            half_width = enlarged_region.shape[1] // 2
            selected_region = enlarged_region[:, 0:half_width]
            selected_height = new_h
        elif region_type == 'right_half':
            # 只保留右半部分
            half_width = enlarged_region.shape[1] // 2
            selected_region = enlarged_region[:, half_width:]
            selected_height = new_h
        elif region_type == 'center':
            # 保留中心部分
            center_h = enlarged_region.shape[0] // 3
            center_w = enlarged_region.shape[1] // 3
            start_h = center_h
            start_w = center_w
            selected_region = enlarged_region[start_h:start_h+center_h, start_w:start_w+center_w]
            selected_height = center_h
        else:
            # 默认保留整个区域
            selected_region = enlarged_region
            selected_height = new_h
        
        # 如果选择的区域太小，进行插值放大
        if selected_region.shape[0] < 100 or selected_region.shape[1] < 100:
            target_height = max(200, selected_region.shape[0] * 3)
            target_width = max(200, selected_region.shape[1] * 3)
            selected_region = cv2.resize(selected_region, (target_width, target_height), 
                                       interpolation=cv2.INTER_CUBIC)
        
        return selected_region, (new_x, new_y, new_w, selected_height)

    def save_debug_image(self, image, filename, region_info=None):
        """保存调试图像"""
        try:
            filepath = os.path.join(self.debug_dir, filename)
            cv2.imwrite(filepath, image)
            if region_info:
                self.get_logger().info(f'保存调试图像: {filepath}, 区域信息: {region_info}')
            else:
                self.get_logger().info(f'保存调试图像: {filepath}')
        except Exception as e:
            self.get_logger().warn(f'保存调试图像失败: {str(e)}')

    def ocr_callback(self, request, response):
        """OCR服务回调函数"""
        try:
            if self.latest_image is None:
                response.success = False
                response.error_msg = "没有可用的图像"
                return response
            
            # 转换图像
            try:
                cv_image = self.bridge.imgmsg_to_cv2(self.latest_image, "bgr8")
            except Exception as e:
                # 尝试其他格式
                try:
                    cv_image = self.bridge.imgmsg_to_cv2(self.latest_image, "rgb8")
                except Exception as e2:
                    try:
                        cv_image = self.bridge.imgmsg_to_cv2(self.latest_image, "mono8")
                    except Exception as e3:
                        self.get_logger().error(f'图像转换失败: {str(e)}, {str(e2)}, {str(e3)}')
                        response.success = False
                        response.error_msg = f"图像转换失败: {str(e)}"
                        return response
            
            # 检查图像是否有效
            if cv_image is None or cv_image.size == 0:
                response.success = False
                response.error_msg = "图像无效或为空"
                return response
            
            # 保存原始图像用于调试
            try:
                self.save_debug_image(cv_image, 'original_image.jpg')
            except Exception as e:
                self.get_logger().warn(f'保存原始图像失败: {str(e)}')
            
            # 预处理图像
            try:
                processed_image = self.preprocess_image_flexible(cv_image)
            except Exception as e:
                self.get_logger().error(f'图像预处理失败: {str(e)}')
                response.success = False
                response.error_msg = f"图像预处理失败: {str(e)}"
                return response
            
            # 保存预处理后的图像用于调试
            try:
                self.save_debug_image(processed_image, 'processed_image.jpg')
            except Exception as e:
                self.get_logger().warn(f'保存预处理图像失败: {str(e)}')
            
            # 提取文本区域
            try:
                text_regions = self.extract_text_regions_flexible(cv_image)
            except Exception as e:
                self.get_logger().error(f'文本区域提取失败: {str(e)}')
                text_regions = []
            
            if not text_regions:
                # 如果没有检测到文本区域，对整个图像进行OCR
                self.get_logger().info("未检测到文本区域，对整个图像进行OCR")
                try:
                    text = pytesseract.image_to_string(processed_image, lang='eng', config='--psm 6')
                except Exception as e:
                    self.get_logger().error(f'全图OCR失败: {str(e)}')
                    response.success = False
                    response.error_msg = f"全图OCR失败: {str(e)}"
                    return response
            else:
                # 对每个文本区域进行OCR，使用灵活的区域放大
                all_texts = []
                for i, region in enumerate(text_regions):
                    try:
                        # 放大文本区域（默认只放大上半部分）
                        enlarged_region, enlarged_coords = self.enlarge_text_region_flexible(
                            processed_image, region, scale_factor=3.0, region_type='upper_half'
                        )
                        
                        # 保存放大后的区域用于调试
                        try:
                            self.save_debug_image(enlarged_region, f'enlarged_region_{i+1}.jpg', 
                                                f'原始区域: {region}, 放大后区域: {enlarged_coords}')
                        except Exception as e:
                            self.get_logger().warn(f'保存放大区域图像失败: {str(e)}')
                        
                        # 对放大后的区域进行预处理
                        enlarged_processed = self.preprocess_image_flexible(enlarged_region)
                        
                        # 保存预处理后的放大区域用于调试
                        try:
                            self.save_debug_image(enlarged_processed, f'processed_enlarged_region_{i+1}.jpg')
                        except Exception as e:
                            self.get_logger().warn(f'保存预处理放大区域图像失败: {str(e)}')
                        
                        # 尝试多种OCR配置
                        ocr_configs = [
                            '--psm 6',   # 假设为统一的文本块
                            '--psm 7',   # 假设为单行文本
                            '--psm 8',   # 假设为单个单词
                            '--psm 13',  # 原始行，不进行页面分割
                            '--psm 10',  # 假设为单个字符
                            '--psm 11'   # 稀疏文本，按顺序查找文本
                        ]
                        
                        region_text = ""
                        for config in ocr_configs:
                            try:
                                text_result = pytesseract.image_to_string(enlarged_processed, lang='eng', config=config)
                                if text_result.strip():
                                    region_text = text_result.strip()
                                    self.get_logger().info(f'区域 {i+1} 使用配置 {config} 识别成功: {region_text}')
                                    break
                            except Exception as e:
                                self.get_logger().warn(f'区域 {i+1} 使用配置 {config} 识别失败: {str(e)}')
                                continue
                        
                        if region_text:
                            all_texts.append(region_text)
                    except Exception as e:
                        self.get_logger().error(f'处理区域 {i+1} 失败: {str(e)}')
                        continue
                
                text = ' '.join(all_texts)
            
            # 清理和验证文本
            text = text.strip()
            if text:
                # 查找类似 "A-1", "A-2" 的模式
                pattern = r'[A-Z]-\d+'
                matches = re.findall(pattern, text)
                
                if matches:
                    response.text = matches[0]  # 返回第一个匹配
                    response.success = True
                    self.get_logger().info(f'OCR识别成功: {response.text}')
                else:
                    response.text = text
                    response.success = True
                    self.get_logger().info(f'OCR识别到文本: {text}，但不符合预期格式')
            else:
                response.success = False
                response.error_msg = "未识别到任何文本"
                self.get_logger().warn("OCR未识别到任何文本")
                
        except Exception as e:
            response.success = False
            response.error_msg = f"OCR处理失败: {str(e)}"
            self.get_logger().error(f'OCR处理失败: {str(e)}')
        
        return response

def main(args=None):
    rclpy.init(args=args)
    node = FlexibleOCRService()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
