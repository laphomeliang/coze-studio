import cv2
import numpy as np
import time
import logging
import pyrealsense2 as rs

logger = logging.getLogger(__name__)


class Camera:
    """
    RealSense相机类，用于控制相机参数、打开相机和显示图像
    """

    def __init__(self, device_id=None):
        """
        初始化RealSense相机对象

        参数:
            device_id: 相机序列号，默认为None（使用第一个可用的RealSense相机）
        """
        self.device_id = device_id
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.profile = None
        self.is_open = False
        self.width = 848
        self.height = 480
        self.fps = 60
        self.color_format = rs.format.bgr8
        self.depth_format = rs.format.z16
        self.enable_depth = False
        self.align = None

    def set_parameters(self, width=None, height=None, fps=None, enable_depth=None):
        """
        设置相机参数

        参数:
            width: 图像宽度
            height: 图像高度
            fps: 帧率
            enable_depth: 是否启用深度流
        """
        if width is not None:
            self.width = width
        if height is not None:
            self.height = height
        if fps is not None:
            self.fps = fps
        if enable_depth is not None:
            self.enable_depth = enable_depth

        # 如果相机已经打开，需要重新打开以应用新参数
        if self.is_open:
            logger.info("📸 相机参数已更新，重新启动相机")
            self.close()
            self.open()

    def open(self):
        """
        打开RealSense相机

        返回:
            bool: 是否成功打开相机
        """
        if self.is_open:
            logger.info("[视觉] 相机已经打开")
            return True
        try:
            # 检查可用设备
            ctx = rs.context()
            devices = ctx.query_devices()
            if len(devices) == 0:
                raise RuntimeError("未检测到RealSense设备")

            # 配置相机
            if self.device_id:
                self.config.enable_device(self.device_id)
                logger.info("[视觉] 指定RealSense设备ID: %s", self.device_id)

            # 配置彩色流
            self.config.enable_stream(
                rs.stream.color, self.width, self.height, self.color_format, self.fps
            )

            # 配置深度流（如果需要）
            if self.enable_depth:
                self.config.enable_stream(
                    rs.stream.depth,
                    self.width,
                    self.height,
                    self.depth_format,
                    self.fps,
                )
                # 创建对齐处理器，将深度帧对齐到彩色帧
                self.align = rs.align(rs.stream.color)
                logger.info("[相机] 深度流已启用")

            # 启动相机流
            self.profile = self.pipeline.start(self.config)
            self.is_open = True

            # 获取实际相机参数
            actual_width, actual_height, actual_fps = self._get_stream_config()
            logger.info(
                f"[相机] RealSense相机已打开，分辨率: {actual_width}x{actual_height}, 帧率: {actual_fps}"
            )

            # 等待自动曝光稳定
            time.sleep(1.0)
            logger.info("[视觉] 等待相机自动曝光稳定...")
            return True

        except RuntimeError as e:
            error_msg = str(e)
            if "No device connected" in error_msg:
                logger.error("❌ 错误: 没有连接RealSense设备，请检查USB连接")
            elif "Permission denied" in error_msg:
                logger.error("🔒 错误: 权限不足，请以管理员权限运行")
            else:
                logger.error("[视觉] 相机初始化失败: %s", error_msg, exc_info=True)
            return False
        except Exception as e:
            logger.error("[视觉] 相机初始化未知错误: %s", e, exc_info=True)
            return False

    def _get_stream_config(self):
        """
        获取当前流的实际配置

        返回:
            tuple: (width, height, fps)
        """
        if not self.is_open:
            return self.width, self.height, self.fps

        color_stream = self.profile.get_stream(rs.stream.color)
        video_stream_profile = color_stream.as_video_stream_profile()
        intrinsics = video_stream_profile.get_intrinsics()
        fps = video_stream_profile.fps()

        return intrinsics.width, intrinsics.height, fps

    def close(self):
        """
        关闭相机
        """
        if self.is_open:
            try:
                self.pipeline.stop()
                self.is_open = False
                logger.info("[视觉] RealSense相机已关闭")
            except RuntimeError as e:
                logger.error("[视觉] 关闭相机时出错: %s", e, exc_info=True)
                # 即使出错也要设置状态为关闭
                self.is_open = False
            except Exception as e:
                logger.error("[视觉] 关闭相机时发生未知错误: %s", e, exc_info=True)
                self.is_open = False

            return True

    def read_frame(self):
        """
        读取一帧图像

        返回:
            dict: 包含彩色图像和深度图像（如果启用）的字典
        """
        if not self.is_open:
            logger.warning("⚠️ 相机未打开，请先调用open()方法")
            return None

        try:
            # 等待一组帧
            frames = self.pipeline.wait_for_frames()

            # 如果启用了深度流，则对齐深度帧到彩色帧
            if self.enable_depth and self.align:
                frames = self.align.process(frames)

            # 获取彩色帧
            color_frame = frames.get_color_frame()
            if not color_frame:
                logger.warning("[视觉] 无法获取彩色图像帧")
                return None

            # 将彩色帧转换为numpy数组
            color_image = np.asanyarray(color_frame.get_data())

            result = {"color": color_image}

            # 如果启用了深度流，获取深度帧
            if self.enable_depth:
                depth_frame = frames.get_depth_frame()
                if depth_frame:
                    # 将深度帧转换为numpy数组
                    depth_image = np.asanyarray(depth_frame.get_data())
                    result["depth"] = depth_image

                    # 创建深度彩色图（用于可视化）
                    depth_colormap = cv2.applyColorMap(
                        cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET
                    )
                    result["depth_colormap"] = depth_colormap

            return result

        except RuntimeError as e:
            logger.error("[视觉] 读取帧时出错: %s", e, exc_info=True)
            return None

    def show_frame(
        self,
        window_name_color="RealSense Color",
        window_name_depth="RealSense Depth",
        delay=1,
    ):
        """
        显示相机图像

        参数:
            window_name_color: 彩色图像窗口名称
            window_name_depth: 深度图像窗口名称
            delay: 显示延迟（毫秒），用于cv2.waitKey()

        返回:
            dict 或 None: 如果成功则返回包含图像帧的字典，否则返回None
        """
        frames = self.read_frame()
        if frames is not None:
            # 显示彩色图像
            cv2.imshow(window_name_color, frames["color"])

            # 如果有深度图像，显示深度彩色图
            if "depth_colormap" in frames:
                cv2.imshow(window_name_depth, frames["depth_colormap"])

            cv2.waitKey(delay)
        return frames

    def __del__(self):
        """
        析构函数，确保相机在对象销毁时被关闭
        """
        self.close()

    def get_camera_info(self):
        """
        获取相机信息

        返回:
            dict: 包含相机信息的字典
        """
        if not self.is_open:
            return {"status": "closed"}

        # 获取设备信息
        device = self.profile.get_device()
        info = {
            "status": "open",
            "name": (
                device.get_info(rs.camera_info.name)
                if device.supports(rs.camera_info.name)
                else "Unknown"
            ),
            "serial_number": (
                device.get_info(rs.camera_info.serial_number)
                if device.supports(rs.camera_info.serial_number)
                else "Unknown"
            ),
            "firmware_version": (
                device.get_info(rs.camera_info.firmware_version)
                if device.supports(rs.camera_info.firmware_version)
                else "Unknown"
            ),
        }

        # 获取流信息
        width, height, fps = self._get_stream_config()
        info.update(
            {
                "width": width,
                "height": height,
                "fps": fps,
                "depth_enabled": self.enable_depth,
            }
        )

        logger.debug(
            "[视觉] 相机信息: %s | 序列号=%s", info["name"], info["serial_number"]
        )
        return info

    def get_depth_at_point(self, x, y):
        """
        获取指定点的深度值（单位：米）

        参数:
            x: 图像中的x坐标
            y: 图像中的y坐标

        返回:
            float: 深度值（米），如果无效则返回None
        """
        if not self.is_open or not self.enable_depth:
            logger.warning("[视觉] 相机未打开或深度流未启用")
            return None

        frames = self.pipeline.wait_for_frames()
        if self.align:
            frames = self.align.process(frames)

        depth_frame = frames.get_depth_frame()
        if not depth_frame:
            logger.warning("[视觉] 无法获取深度帧")
            return None

        # 获取深度值（单位：米）
        depth = depth_frame.get_distance(x, y)
        return depth


# 使用示例
if __name__ == "__main__":
    # 设置日志级别
    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s - %(levelname)s - %(message)s"
    )

    # 创建RealSense相机对象
    cam = Camera()  # 使用第一个可用的RealSense相机

    # 设置参数
    cam.set_parameters(width=848, height=480, fps=30, enable_depth=True)

    # 打开相机
    if cam.open():
        try:
            logger.info("🎬 开始视频流，按ESC键退出")
            # 显示10秒的视频流
            start_time = time.time()
            while time.time() - start_time < 10:
                frames = cam.show_frame("RealSense 彩色", "RealSense 深度")

                # 按ESC键退出
                if cv2.waitKey(1) == 27:
                    logger.info("[测试] 用户按ESC键退出")
                    break

                # 如果有彩色图像，获取中心点的深度
                if frames and "color" in frames:
                    h, w = frames["color"].shape[:2]
                    center_x, center_y = w // 2, h // 2
                    depth = cam.get_depth_at_point(center_x, center_y)
                    if depth:
                        logger.info(
                            f"📏 中心点 ({center_x}, {center_y}) 的深度: {depth:.3f} 米"
                        )

        finally:
            # 关闭相机和窗口
            logger.info("🔚 程序结束，清理资源")
            cam.close()
            cv2.destroyAllWindows()
    else:
        logger.error("❌ 相机打开失败，程序退出")
