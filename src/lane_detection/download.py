import os
import requests

def download_models():
    # 创建模型目录
    model_dir = 'models'
    os.makedirs(model_dir, exist_ok=True)
    
    # 模型文件URL
    model_urls = {
        'detect.prototxt': 'https://raw.githubusercontent.com/WeChatCV/opencv_3rdparty/wechat_qrcode/detect.prototxt',
        'detect.caffemodel': 'https://raw.githubusercontent.com/WeChatCV/opencv_3rdparty/wechat_qrcode/detect.caffemodel',
        'sr.prototxt': 'https://raw.githubusercontent.com/WeChatCV/opencv_3rdparty/wechat_qrcode/sr.prototxt',
        'sr.caffemodel': 'https://raw.githubusercontent.com/WeChatCV/opencv_3rdparty/wechat_qrcode/sr.caffemodel'
    }
    
    # 下载每个文件
    for filename, url in model_urls.items():
        filepath = os.path.join(model_dir, filename)
        print(f'下载 {filename}...')
        
        response = requests.get(url)
        if response.status_code == 200:
            with open(filepath, 'wb') as f:
                f.write(response.content)
            print(f'{filename} 下载完成')
        else:
            print(f'{filename} 下载失败')
            return False
    
    return True

if __name__ == '__main__':
    if download_models():
        print('所有模型文件下载完成')
    else:
        print('下载失败')