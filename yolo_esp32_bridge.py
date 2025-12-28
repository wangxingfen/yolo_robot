
import cv2
import base64
import json
import time
import numpy as np
from ultralytics import YOLO

# 尝试导入pyserial库
try:
    import serial
    from serial.tools import list_ports
    SERIAL_AVAILABLE = True
except ImportError:
    print("警告: pyserial库未安装，请使用 pip install pyserial 安装")
    SERIAL_AVAILABLE = False
    # 创建一个模拟的串口类以避免错误
    class MockSerial:
        def __init__(self, port, baudrate, timeout=1):
            self.port = port
            self.baudrate = baudrate
            self.timeout = timeout
            self.is_open = False
            print(f"模拟串口 {port}，波特率 {baudrate}")
        
        def write(self, data):
            if not self.is_open:
                return
            print(f"模拟发送数据: {data}")
        
        def close(self):
            self.is_open = False
            print("模拟串口已关闭")
    
    serial = type('serial', (), {'Serial': MockSerial})

class YOLOEsp32Bridge:
    """将YOLO检测结果通过串口发送到ESP32的桥梁类"""

    def __init__(self, model_path="yolo11n.pt", serial_port='COM3', baud_rate=115200):
        """
        初始化YOLO模型和串口连接

        参数:
            model_path: YOLO模型路径
            serial_port: 串口名称
            baud_rate: 波特率
        """
        self.model = YOLO(model_path)
        self.confidence_threshold = 0.6  # 提高置信度阈值，减少误检，提高处理速度
        self.serial_port = serial_port
        self.baud_rate = baud_rate
        self.serial_conn = None
        self.frame_count = 0
        self.process_every_n_frames = 3  # 减少跳过帧数，提高响应速度

        # 初始化串口连接
        if not SERIAL_AVAILABLE:
            print("pyserial库不可用，使用模拟模式")
            self.serial_conn = serial.Serial(serial_port, baud_rate, timeout=1)
            self.serial_conn.is_open = True
            return
            
        try:
            # 检查串口是否存在
            ports = [port.device for port in list_ports.comports()]
            if serial_port not in ports:
                print(f"警告: 串口 {serial_port} 不存在，可用串口: {ports}")
            
            self.serial_conn = serial.Serial(serial_port, baud_rate, timeout=1)
            print(f"已连接到串口: {serial_port}")
        except Exception as e:
            print(f"无法连接到串口 {serial_port}: {e}")
            self.serial_conn = None

    def process_frame(self, frame):
        """
        处理单帧图像，进行YOLO检测并将结果发送到ESP32

        参数:
            frame: 输入图像帧

        返回:
            带有检测结果的标注图像
        """
        self.frame_count += 1

        # 每N帧处理一次，减少计算负担
        if self.frame_count % self.process_every_n_frames != 0:
            return frame

        # 使用YOLO进行检测
        results = self.model(frame, verbose=False)

        # 提取检测结果
        detections = []
        for result in results:
            boxes = result.boxes
            if boxes is not None:
                for box in boxes:
                    cls = int(box.cls[0])  # 类别
                    conf = float(box.conf[0])  # 置信度

                    if conf >= self.confidence_threshold:
                        xyxy = box.xyxy[0].tolist()  # 边界框坐标 [x1, y1, x2, y2]

                        # 获取类别名称
                        names = result.names
                        label = names[cls]

                        detection = {
                            'label': label,
                            'confidence': conf,
                            'x': int(xyxy[0]),
                            'y': int(xyxy[1]),
                            'width': int(xyxy[2] - xyxy[0]),
                            'height': int(xyxy[3] - xyxy[1])
                        }
                        detections.append(detection)

        # 将检测结果发送到ESP32
        if self.serial_conn and detections:
            self.send_detections_to_esp32(detections)

        # 绘制检测结果
        annotated_frame = results[0].plot()
        return annotated_frame

    def send_detections_to_esp32(self, detections):
        """
        将检测结果通过串口发送到ESP32

        参数:
            detections: 检测结果列表
        """
        try:
            # 构建JSON消息
            message = {
                'type': 'detection',
                'count': len(detections),
                'objects': detections
            }

            # 转换为JSON字符串并发送
            json_str = json.dumps(message) + '\n'
            self.serial_conn.write(json_str.encode('utf-8'))
            print(f"已发送 {len(detections)} 个检测结果到ESP32")

        except Exception as e:
            print(f"发送检测结果到ESP32失败: {e}")

    def capture_and_process_from_esp32(self):
        """从ESP32摄像头获取图像并处理"""
        if not self.serial_conn:
            print("串口未连接，无法从ESP32获取图像")
            return

        print("ESP32摄像头桥接已启动，按 'q' 键退出")
        last_capture_time = 0
        capture_interval = 100  # 毫秒，减少捕获间隔以提高帧率

        while True:
            # 检查是否按下 'q' 键
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

            # 控制捕获频率
            current_time = time.time() * 1000  # 转换为毫秒
            if current_time - last_capture_time < capture_interval:
                continue
            last_capture_time = current_time

            # 发送拍照指令到ESP32
            try:
                self.serial_conn.write(b'1')
                self.serial_conn.flush()  # 确保数据立即发送
                print("已发送拍照指令到ESP32")
            except Exception as e:
                print(f"发送拍照指令失败: {e}")
                continue

            # 等待并接收ESP32返回的图像base64数据
            try:
                # 读取串口数据直到遇到换行符
                response = ""
                start_time = time.time()
                timeout_seconds = 10  # 增加超时时间到10秒，处理大图像

                # 读取数据直到收到换行符或超时
                while True:
                    if self.serial_conn.in_waiting > 0:
                        # 一次读取更多数据，提高效率
                        chunk = self.serial_conn.read(self.serial_conn.in_waiting).decode('utf-8', errors='ignore')
                        response += chunk

                        # 检查是否收到完整的JSON消息（以换行符结束）
                        if ' ' in response:
                            response = response.split(' ')[0]  # 只取第一行
                            break

                    # 检查超时
                    if time.time() - start_time > timeout_seconds:
                        print("等待ESP32响应超时")
                        break

                if not response:
                    continue

                # 尝试解析JSON响应
                try:
                    # 检查JSON是否完整，确保有开始和结束的花括号
                    if not response.strip().startswith('{') or not response.strip().endswith('}'):
                        # 尝试找到最后一个完整的花括号
                        last_brace = response.rfind('}')
                        if last_brace > 0:
                            response = response[:last_brace+1]
                        else:
                            print("接收到的JSON数据不完整")
                            continue

                    json_response = json.loads(response)
                    if 'image' in json_response and json_response['image'] != "error":
                        # 解码base64图像
                        img_data = base64.b64decode(json_response['image'])
                        nparr = np.frombuffer(img_data, np.uint8)
                        # 使用IMREAD_COLOR加速解码
                        frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)

                        # 缩小图像尺寸以提高处理速度
                        if frame is not None and frame.shape[0] > 480:
                            scale = 480 / frame.shape[0]
                            width = int(frame.shape[1] * scale)
                            frame = cv2.resize(frame, (width, 480), interpolation=cv2.INTER_LINEAR)

                        if frame is not None:
                            # 处理帧
                            annotated_frame = self.process_frame(frame)

                            # 显示结果
                            cv2.imshow("YOLO Detection - ESP32 Bridge", annotated_frame)
                        else:
                            print("无法解码图像")
                    else:
                        print("ESP32返回错误或无图像数据")
                except json.JSONDecodeError as e:
                    print(f"无法解析ESP32响应: {e}")
                    # 尝试修复不完整的JSON数据
                    try:
                        # 查找JSON开始和结束位置
                        start_idx = response.find('{')
                        end_idx = response.rfind('}')

                        if start_idx >= 0 and end_idx > start_idx:
                            fixed_json = response[start_idx:end_idx+1]
                            json_response = json.loads(fixed_json)

                            if 'image' in json_response and json_response['image'] != "error":
                                # 解码base64图像
                                img_data = base64.b64decode(json_response['image'])
                                nparr = np.frombuffer(img_data, np.uint8)
                                frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)

                                if frame is not None:
                                    # 处理帧
                                    annotated_frame = self.process_frame(frame)

                                    # 显示结果
                                    cv2.imshow("YOLO Detection - ESP32 Bridge", annotated_frame)
                                    print("成功修复并处理图像数据")
                                else:
                                    print("无法解码图像")
                            else:
                                print("ESP32返回错误或无图像数据")
                        else:
                            print("无法修复JSON数据")
                    except Exception as fix_error:
                        print(f"修复JSON失败: {fix_error}")
                        print(f"接收到的数据长度: {len(response)}")
            except Exception as e:
                print(f"从ESP32接收图像失败: {e}")

        cv2.destroyAllWindows()

        # 关闭串口连接
        if self.serial_conn:
            self.serial_conn.close()

    def capture_and_process(self):
        """从本地摄像头捕获图像并处理"""
        # 初始化摄像头
        cap = cv2.VideoCapture(0)
        # 设置摄像头参数
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_FPS, 30)

        if not cap.isOpened():
            print("无法打开摄像头")
            return

        print("本地摄像头已打开，按 'q' 键退出")

        while True:
            ret, frame = cap.read()
            if not ret:
                print("无法获取摄像头画面，尝试重新连接...")
                cap.release()
                cap = cv2.VideoCapture(0)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                cap.set(cv2.CAP_PROP_FPS, 30)
                if not cap.isOpened():
                    print("重新连接失败")
                    break
                continue

            # 处理帧
            annotated_frame = self.process_frame(frame)

            # 显示结果
            cv2.imshow("YOLO Detection - ESP32 Bridge", annotated_frame)

            # 按 'q' 键退出
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        cap.release()
        cv2.destroyAllWindows()

        # 关闭串口连接
        if self.serial_conn:
            self.serial_conn.close()

    def send_image_to_esp32(self, frame):
        """
        将图像帧转换为base64并发送到ESP32

        参数:
            frame: 要发送的图像帧
        """
        if not self.serial_conn:
            print("串口未连接")
            return False

        try:
            # 调整图像大小以减少数据量
            small_frame = cv2.resize(frame, (320, 240))

            # 编码为JPEG
            _, buffer = cv2.imencode('.jpg', small_frame, [cv2.IMWRITE_JPEG_QUALITY, 70])

            # 转换为base64
            img_base64 = base64.b64encode(buffer).decode('utf-8')

            # 构建消息
            message = {
                'type': 'image',
                'data': img_base64
            }

            # 转换为JSON字符串并发送
            json_str = json.dumps(message) + '\n'
            self.serial_conn.write(json_str.encode('utf-8'))
            print("已发送图像到ESP32")
            return True

        except Exception as e:
            print(f"发送图像到ESP32失败: {e}")
            return False

def main():
    """主函数"""
    # 根据实际串口修改
    bridge = YOLOEsp32Bridge(model_path="yolo11n.pt", serial_port='COM19', baud_rate=115200)
    bridge.capture_and_process_from_esp32()  # 使用ESP32摄像头

if __name__ == "__main__":
    main()
