import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from rcl_interfaces.msg import ParameterDescriptor,IntegerRange
from rcl_interfaces.msg import SetParametersResult
import cv2
import numpy as np
import urllib.error
import urllib.request
import time
import threading
import socket


class CameraDriver(Node):
    def __init__(self):
        super().__init__('fishbot_camera')
        self.publisher_ = self.create_publisher(Image, 'fishbot_camera_raw', 10)
        self.cv_bridge = CvBridge()
        self.last_recv_img_time = 0
        self.camera_ip = None
        self.url = None
        self.rate = 0.0
        self.shutdown_event = threading.Event()
        self.udp_socket = None
        self.stream = None
        self.thread_readimg = None
        # 声明参数
        # 图像质量
        self.declare_param_with_range('quality', 8 ,4,64)
        # 图像大小
        self.declare_param_with_range('framesize', 7 ,0,13)
        # LED亮度
        self.declare_param_with_range('led_intensity', 48 ,0,255)
        self.declare_param_with_range('hmirror', 0 ,0,1)
        self.declare_param_with_range('vflip', 1 ,0,1)
        self.declare_param_with_range('face_detect', 0 ,0,1)
        self.declare_param_with_range('special_effect', 0 ,0,6)
        self.thread_wait_connect = threading.Thread(
            target=self.wait_connect,
            daemon=True,
        )
        self.thread_wait_connect.start()
        self.add_on_set_parameters_callback(self.parameter_callback)

    def parameter_callback(self, parameters):
        for parameter in parameters:
            self.get_logger().info(f'参数 {parameter.name} 设置为：{parameter.value}')
            self.sync_param(parameter.name,parameter.value)
        return SetParametersResult(successful=True)
    
    # 收到参数改变请求，发送request同步该参数
    def sync_param(self,name,value):
        if self.camera_ip:
            url = f'http://{self.camera_ip}/control?var={name}&val={value}'
            try:  
                with urllib.request.urlopen(url) as response:  
                    return response.read().decode('utf-8')  # 读取并解码响应内容  
            except urllib.error.URLError as e:  
                self.get_logger().error(f"发生错误：{e}")  
                return None  
            time.sleep(0.1)

    def declare_param_with_range(self,name,value,start,end):
        pd = ParameterDescriptor()
        pd_range = IntegerRange()
        pd_range.from_value = start
        pd_range.to_value = end
        pd_range.step = 1
        pd.integer_range.append(pd_range)
        self.declare_parameter(name,value,pd) 
    
    def sync_all_param(self):
        self.sync_param('led_intensity',self.get_parameter('led_intensity').value)
        self.sync_param('quality',self.get_parameter('quality').value)
        self.sync_param('framesize',self.get_parameter('framesize').value)
        self.sync_param('hmirror',self.get_parameter('hmirror').value)
        self.sync_param('vflip',self.get_parameter('vflip').value)
        self.sync_param('face_detect',self.get_parameter('face_detect').value)
        self.sync_param('special_effect',self.get_parameter('special_effect').value)
        

    def wait_connect(self):
        self.udp_port = 8887
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_socket.bind(('', self.udp_port))
        self.udp_socket.settimeout(1.0)

        while not self.shutdown_event.is_set():
            try:
                _, addr = self.udp_socket.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            # print(f"Received message from {addr}: {data.decode('utf-8')}")
            if time.time()-self.last_recv_img_time>=30.0:
                self.last_recv_img_time = time.time()
                self.camera_ip = addr[0]
                self.url = f'http://{self.camera_ip}:81/stream'
                self.get_logger().info(f"start read image thread {self.url}")
                # syc param 
                self.sync_all_param()
                if (
                    self.thread_readimg is None
                    or not self.thread_readimg.is_alive()
                ):
                    self.thread_readimg = threading.Thread(
                        target=self.stream_image,
                        daemon=True,
                    )
                    self.thread_readimg.start()
                self.rate = 1

    def stream_image(self):
        try:
            self.stream = urllib.request.urlopen(self.url, timeout=5.0)
        except Exception as exc:
            if not self.shutdown_event.is_set():
                self.get_logger().error(f"打开图像流失败：{exc}")
            return
        self.stream_bytes = b' '
        self.count = 0
        self.last_time = time.time()
        self.last_recv_img_time = time.time()
        while not self.shutdown_event.is_set() and rclpy.ok():
            try:
                chunk = self.stream.read(128)
            except Exception as exc:
                if not self.shutdown_event.is_set():
                    self.get_logger().error(f"读取图像流失败：{exc}")
                break
            if not chunk:
                continue
            self.stream_bytes += chunk
            first = self.stream_bytes.find(b'\xff\xd8')
            last = self.stream_bytes.find(b'\xff\xd9')
            if first != -1 and last != -1:
                if last < first:
                    self.stream_bytes = self.stream_bytes[last + 2:]
                else:
                    jpg = self.stream_bytes[first:last + 2]
                    self.stream_bytes = self.stream_bytes[last + 2:]
                    nimage = np.frombuffer(jpg, dtype=np.uint8)
                    image = cv2.imdecode(nimage, cv2.IMREAD_COLOR)
                    self.count += 1
                    self.last_recv_img_time = time.time()
                    if int(time.time() - self.last_time) >= 2:
                        self.rate = self.count / (time.time() - self.last_time)
                        self.get_logger().info("平均帧率 %s" % str(self.rate))
                        self.last_time = time.time()
                        self.count = 0
                    # 将图像转换为ROS图像消息并发布
                    if self.shutdown_event.is_set():
                        break
                    ros_image = self.cv_bridge.cv2_to_imgmsg(image, "bgr8")
                    self.publisher_.publish(ros_image)
        if self.stream is not None:
            try:
                self.stream.close()
            except Exception:
                pass
            self.stream = None

    def destroy_node(self):
        self.shutdown_event.set()
        if self.udp_socket is not None:
            try:
                self.udp_socket.close()
            except OSError:
                pass
            self.udp_socket = None
        if self.stream is not None:
            try:
                self.stream.close()
            except Exception:
                pass
            self.stream = None
        current_thread = threading.current_thread()
        if (
            self.thread_wait_connect.is_alive()
            and self.thread_wait_connect is not current_thread
        ):
            self.thread_wait_connect.join(timeout=2.0)
        if (
            self.thread_readimg is not None
            and self.thread_readimg.is_alive()
            and self.thread_readimg is not current_thread
        ):
            self.thread_readimg.join(timeout=2.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
