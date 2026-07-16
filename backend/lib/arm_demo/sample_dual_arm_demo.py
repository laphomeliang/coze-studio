#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
双机械臂视觉伺服控制系统

Author: 1078
Date: 2025-11-24
Version: 4.0 (Multi-Stage Visual Servo & Force/Position Control)
"""

# ====================== 导入与元数据 ======================
import trio
import cv2
import logging
import colorlog
import time
import socket
import json
import numpy as np
from collections import deque
from dataclasses import dataclass, field
from typing import Tuple, Optional, List, Dict, Any
from enum import Enum, auto
from abc import ABC, abstractmethod
from contextlib import contextmanager
from scipy.spatial.transform import Rotation as R

# 导入项目模块
from pic_process.ball_detection import detect_balls
from pic_process.fps_counter import FPSCounter
from robot_control import (
    Master_RobotController,
    Slave_RobotController,
    DualArmCoordinator,
)
from robot_control.force_position_controller import (
    ForcePositionController,
    ForceControlParam,
    GRASP_FORCE_PARAM,
    RELEASE_FORCE_PARAM,
    create_default_force_controller,
)
from robot_control.safe_grasping_zone_checker import (
    SafeGraspingZoneChecker,
    SafeZoneConfig,
    SafeZoneCheckMode,
    create_default_safe_zone_checker,
    create_safe_zone_checker_from_system_config,
    InterferenceZoneConfig,
    InterferenceZoneChecker,
    InterferenceRuleType,
)
from camera_control.camera import Camera
from utils.kalman_filter import AdaptiveKalmanFilter
from utils.utilities import *
from utils.PallasSDK import Controller, Location


def _sdk_set_force_mode_param(
    robot,
    *,
    frame: int,
    selector: List[bool],
    wrench: List[float],
    limit: List[float],
    source: int,
    time: int,
    method: int,
    distance: float = 0.0,
):
    robot.set_force_mode_param(
        frame=frame,
        selector=[bool(flag) for flag in selector],
        wrench=wrench,
        limit=limit,
        source=source,
        time=time,
        method=method,
        distance=distance,
    )


def _sdk_set_force_mode(robot, enabled_or_mode):
    if isinstance(enabled_or_mode, bool):
        # 该项目的布尔开关语义为“进入/退出力位混合模式”
        mode = 2 if enabled_or_mode else 0
    else:
        mode = int(enabled_or_mode)
    robot.set_force_mode(mode)


def _sdk_emg_cmd(robot, cmd: int, ip: str = ""):
    emg_method = getattr(robot, "emg_cmd", None)
    if emg_method is None:
        legacy_method = getattr(robot, "EMGCmd", None)
        if legacy_method is None:
            raise AttributeError(
                "当前 PallasSDK 未暴露 emg_cmd 接口，无法执行双臂 EMG 协同指令"
            )
        return legacy_method(cmd, ip) if ip else legacy_method(cmd)
    # 新版SDK的pybind11绑定未导出默认参数，需要显式传入 timeout 和 handle
    # C++默认值: timeout=MACRO_CMD_TIMEOUT(10000), handle=MACRO_CMD_HANDLE(0)
    return emg_method(cmd, ip, 10000, 0)


# ====================== 安全区域可视化器 ======================


class SafeZoneVisualizer:
    """安全区域可视化器"""

    @staticmethod
    def draw_safety_zone_overlay(
        image: np.ndarray,
        safe_status: Dict[str, Any],
        zone_checker,
    ) -> np.ndarray:
        """
        在图像上绘制安全区域状态叠加层

        Args:
            image: 原始图像
            safe_status: 安全状态信息
            zone_checker: 安全区域检查器

        Returns:
            绘制后的图像
        """
        h, w = image.shape[:2]
        overlay = image.copy()

        # 根据检测模式确定面板高度
        check_mode = safe_status.get("check_mode", "BALL")
        panel_h = 220 if check_mode == "DUAL_ARM" else 190

        # 绘制安全区域状态面板
        panel_x = 10
        panel_y = h - panel_h - 10
        panel_w = 380

        # 半透明背景
        cv2.rectangle(
            overlay,
            (panel_x, panel_y),
            (panel_x + panel_w, panel_y + panel_h),
            (0, 0, 0),
            -1,
        )
        cv2.addWeighted(overlay, 0.3, image, 0.7, 0, image)

        # 标题
        title = f"SAFE ZONE STATUS ({check_mode})"
        cv2.putText(
            image,
            title,
            (panel_x + 10, panel_y + 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2,
        )

        # 状态指示器
        status = safe_status.get("current_status", "UNKNOWN")
        status_colors = {
            "SAFE": (0, 255, 0),  # 绿色
            "UNSAFE": (0, 0, 255),  # 红色
            "UNKNOWN": (128, 128, 128),  # ���色
        }
        status_color = status_colors.get(status, (255, 255, 255))

        # 大圆点指示器
        cv2.circle(image, (panel_x + 340, panel_y + 30), 20, status_color, -1)
        cv2.circle(image, (panel_x + 340, panel_y + 30), 20, (255, 255, 255), 2)

        # 详细信息
        y_offset = panel_y + 55
        line_height = 22

        # 根据检测模式显示不同信息
        if check_mode == "DUAL_ARM":
            info_texts = [
                f"Status: {status}",
                f"Master Safe: {safe_status.get('master_safe', 'N/A')}",
                f"Slave Safe: {safe_status.get('slave_safe', 'N/A')}",
                f"Master Dist: {safe_status.get('master_distance_xy', 0.0) * 1000:.1f} mm",
                f"Slave Dist: {safe_status.get('slave_distance_xy', 0.0) * 1000:.1f} mm",
                f"Consecutive: {safe_status.get('consecutive_frames', 0)}",
                f"Safe Radius: {zone_checker.config.safe_radius * 1000:.1f} mm",
            ]
        else:
            info_texts = [
                f"Status: {status}",
                f"Distance XY: {safe_status.get('distance_xy', 0.0) * 1000:.1f} mm",
                f"Z Position: {safe_status.get('z_position', 0.0) * 1000:.1f} mm",
                f"Consecutive Frames: {safe_status.get('consecutive_frames', 0)}",
                f"Safe Radius: {zone_checker.config.safe_radius * 1000:.1f} mm",
            ]

        for i, text in enumerate(info_texts):
            cv2.putText(
                image,
                text,
                (panel_x + 10, y_offset + i * line_height),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 255),
                1,
            )

        # 进度条(连续帧进度)
        if status == "SAFE":
            max_frames = zone_checker.config.unsafe_to_safe_frames
            progress_color = (0, 255, 0)
        else:
            max_frames = zone_checker.config.safe_to_unsafe_frames
            progress_color = (0, 0, 255)

        progress = min(safe_status.get("consecutive_frames", 0) / max_frames, 1.0)
        progress_width = int(350 * progress)

        progress_y = panel_y + panel_h - 25
        cv2.rectangle(
            image,
            (panel_x + 15, progress_y),
            (panel_x + 15 + progress_width, progress_y + 15),
            progress_color,
            -1,
        )
        cv2.rectangle(
            image,
            (panel_x + 15, progress_y),
            (panel_x + 365, progress_y + 15),
            (255, 255, 255),
            2,
        )

        return image


# ====================== 工具函数 ======================


class UDPBallBroadcaster:
    """UDP小球位置广播器"""

    def __init__(self, port: int = 1050, ip: str = "127.0.0.1"):
        """
        初始化UDP广播器

        Args:
            port: 广播端口,默认1050
            ip: 目标IP地址,默认本地回环
        """
        self.port = port
        self.ip = ip
        self.socket = None
        self.is_initialized = False
        self.last_ball_id = 1

    def initialize(self):
        """初始化UDP socket"""
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            self.socket.setblocking(False)
            self.is_initialized = True
            return True
        except Exception as e:
            return False

    def send_ball_position(
        self,
        position: Optional[np.ndarray] = None,
        ball_id: int = 1,
        is_grasped: bool = False,
        system_state: str = "UNKNOWN",
    ):
        """发送小球位置信息"""
        if not self.is_initialized or self.socket is None:
            return False

        try:
            if position is not None:
                # x = float(f"{position[0] * 1000:.3f}")
                # y = float(f"{position[1] * 1000:.3f}")
                # z = float(f"{position[2] * 1000:.3f}")

                # 发送的是小球在相机坐标系下的位置 单位：mm
                x = float(f"{position[0] :.3f}")
                y = float(f"{position[1] :.3f}")
                z = float(f"{position[2] :.3f}")
            else:
                x, y, z = 0.0, 0.0, 0.0

            message_data = {
                "ball_id": ball_id,
                "position": {"x": x, "y": y, "z": z},
                "timestamp": time.time(),
                "has_ball": position is not None,
                "is_grasped": is_grasped,
                "system_state": system_state,
            }

            message_json = json.dumps(message_data, ensure_ascii=False)
            message_bytes = message_json.encode("utf-8")
            self.socket.sendto(message_bytes, (self.ip, self.port))
            return True

        except Exception as e:
            return False

    def close(self):
        """关闭UDP socket"""
        if self.socket:
            try:
                self.socket.close()
            except:
                pass
            finally:
                self.socket = None
                self.is_initialized = False


def estimate_ball_distance(
    pixel_radius: float, real_diameter: float, focal_length: float
) -> float:
    """根据小球在图像中的半径估计距离"""

    if pixel_radius == 0:
        logger.info(f"[多阶段伺服] 像素半径为0，无法估算距离")
        return None

    distance = (real_diameter * focal_length) / (2.0 * pixel_radius)

    return distance


def pixel_to_camera_coords_improved(
    pixel_x: float,
    pixel_y: float,
    distance: float,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> Tuple[float, float, float]:
    """将像素坐标转换为相机坐标系下的3D坐标(改进版,包含畸变校正)"""

    pixel_point = np.array([[pixel_x, pixel_y]], dtype=np.float32)

    undistorted_normalized = cv2.undistortPoints(
        pixel_point, camera_matrix, dist_coeffs, P=None
    )

    x_norm = undistorted_normalized[0, 0, 0]
    y_norm = undistorted_normalized[0, 0, 1]

    Z = distance
    X = x_norm * Z
    Y = y_norm * Z

    return X, Y, Z


def convert_camera_to_base_frame(
    position: np.ndarray,
    rotation: np.ndarray,
    current_pose: np.ndarray,
    hand_eye_matrix: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """将相机坐标系下的位姿转换到机械臂基坐标系"""
    try:

        # 构建手眼变换矩阵 T_hand_eye
        hand_eye_rot = R.from_euler(
            "zyz", hand_eye_matrix[3:], degrees=True
        ).as_matrix()
        hand_eye_trans = hand_eye_matrix[:3].reshape(3, 1) / 1000.0  # mm -> m
        T_hand_eye = np.vstack(
            (np.hstack((hand_eye_rot, hand_eye_trans)), np.array([0, 0, 0, 1]))
        )

        # 构建相机到目标变换矩阵 T_cam_obj
        cam_to_obj_rot = R.from_rotvec(rotation).as_matrix()
        cam_to_obj_trans = position.reshape(3, 1) / 1000.0  # mm -> m
        T_cam_obj = np.vstack(
            (np.hstack((cam_to_obj_rot, cam_to_obj_trans)), np.array([0, 0, 0, 1]))
        )

        # 构建基坐标系到末端执行器变换矩阵 T_base_ee
        base_to_ee_rot = R.from_euler("zyz", current_pose[3:], degrees=True).as_matrix()
        base_to_ee_trans = current_pose[:3].reshape(3, 1) / 1000.0  # mm -> m
        T_base_ee = np.vstack(
            (np.hstack((base_to_ee_rot, base_to_ee_trans)), np.array([0, 0, 0, 1]))
        )

        # 最终变换
        T_base_obj = T_base_ee @ T_hand_eye @ T_cam_obj

        base_position = T_base_obj[:3, 3].flatten()
        base_rotation = R.from_matrix(T_base_obj[:3, :3]).as_rotvec()

        return base_position, base_rotation

    except Exception as e:
        print(f"\n❌ 坐标转换错误: {str(e)}")
        raise RuntimeError(f"在坐标转换过程中发生错误: {str(e)}") from e


def transform_velocity_cam2base(
    camera_velocity: List[float],
    current_pose: List[float],
    hand_eye_params: List[float],
) -> List[float]:
    """将相机坐标系下的速度转换到机器人基座标系"""

    def euler_to_rotmat_zyz(z1: float, y: float, z2: float) -> np.ndarray:
        """欧拉角转旋转矩阵 (ZYZ顺序)"""
        Rz1 = np.array(
            [[np.cos(z1), -np.sin(z1), 0], [np.sin(z1), np.cos(z1), 0], [0, 0, 1]]
        )
        Ry = np.array(
            [[np.cos(y), 0, np.sin(y)], [0, 1, 0], [-np.sin(y), 0, np.cos(y)]]
        )
        Rz2 = np.array(
            [[np.cos(z2), -np.sin(z2), 0], [np.sin(z2), np.cos(z2), 0], [0, 0, 1]]
        )
        return Rz1 @ Ry @ Rz2

    hand_eye_rot = np.deg2rad(
        [hand_eye_params[3], hand_eye_params[4], hand_eye_params[5]]
    )
    end_effector_rot = np.deg2rad([current_pose[3], current_pose[4], current_pose[5]])

    R_hand_eye = euler_to_rotmat_zyz(hand_eye_rot[0], hand_eye_rot[1], hand_eye_rot[2])
    R_end_to_base = euler_to_rotmat_zyz(
        end_effector_rot[0], end_effector_rot[1], end_effector_rot[2]
    )

    v_camera = np.array(camera_velocity[:3])
    w_camera = (
        np.array(camera_velocity[3:]) if len(camera_velocity) > 3 else np.zeros(3)
    )

    t_hand_eye = (
        np.array([hand_eye_params[0], hand_eye_params[1], hand_eye_params[2]]) / 1000.0
    )

    w_ee = R_hand_eye @ w_camera
    w_base = R_end_to_base @ w_ee

    v_ee = R_hand_eye @ v_camera + np.cross(w_ee, t_hand_eye)
    v_base = R_end_to_base @ v_ee

    base_velocity = np.concatenate([v_base, w_base]).tolist()
    return base_velocity


# ====================== 配置管理系统 ======================


class VisualServoStage(Enum):
    """视觉伺服子阶段 - 仅用于VISUAL_SERVO状态"""

    APPROACH = "approach"  # 快速接近
    FINE_ADJUST = "fine_adjust"  # 精细调整
    GRASPING = "grasping"  # 预夹持位姿
    CONVERGED = "converged"  # 收敛完成(替代原来的GRASPED)
    SAFE_HOVERING = "safe_hovering"  # 安全悬停


class ForceControlStage(Enum):
    """力位控制子阶段 - 仅用于FORCE_POSITION_CONTROL状态"""

    PREPARING = "preparing"  # 准备阶段(退出视觉伺服)
    GRASPING = "grasping"  # 力控夹持
    TRANSPORTING = "transporting"  # EMG协同运输
    RELEASING = "releasing"  # 释放小球
    COMPLETED = "completed"  # 完成


@dataclass
class VisualServoStageConfig:
    """单阶段配置"""

    stage_name: str  # 阶段名称
    desired_pose: List[float]  # 期望位姿 [rx, ry, rz, tx, ty, tz]
    dual_arm_offset: np.ndarray  # 双臂间距 [dx, dy, dz, drx, dry, drz]
    vs_lambda_0: float  # 视觉伺服lambda_0
    vs_lambda_inf: float  # 视觉伺服lambda_inf
    vs_lambda_prime_0: float  # 视觉伺服lambda_prime_0
    vs_v_gain: float  # 速度增益
    dual_arm_kp: float  # 双臂PID比例增益
    dual_arm_ki: float  # 双臂PID积分增益
    dual_arm_kd: float  # 双臂PID微分增益
    dual_arm_max_velocity: float  # 双臂最大速度
    position_error_threshold: float  # 位置误差阈值(m)
    consecutive_frames_required: int  # 连续帧数要求
    max_lost_frames: int  # 最大丢失帧数
    regression_threshold: Optional[float] = None  # 回退阈值(m)


# 阶段1: 快速接近
APPROACH_CONFIG = VisualServoStageConfig(
    stage_name="APPROACH",
    desired_pose=[0.0, 0.0, 0.0, 0.03, 0.01, 0.18],  # Z轴200mm
    dual_arm_offset=np.array([250.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    vs_lambda_0=4000.0,
    vs_lambda_inf=8.0,
    vs_lambda_prime_0=8000.0,
    vs_v_gain=6.0,
    dual_arm_kp=4.0,
    dual_arm_ki=0.04,
    dual_arm_kd=0.3,
    dual_arm_max_velocity=200.0,
    position_error_threshold=0.03,  # 30mm
    consecutive_frames_required=15,
    max_lost_frames=5,
    regression_threshold=None,
)

# 阶段2: 精细调整
FINE_ADJUST_CONFIG = VisualServoStageConfig(
    stage_name="FINE_ADJUST",
    desired_pose=[0.0, 0.0, 0.0, 0.03, 0.01, 0.14],  # Z轴100mm
    dual_arm_offset=np.array([230.0, 0.0, 5.0, 0.0, 0.0, 0.0]),
    vs_lambda_0=4000.0,
    vs_lambda_inf=4.0,
    vs_lambda_prime_0=8000.0,
    vs_v_gain=4.0,
    dual_arm_kp=3.0,
    dual_arm_ki=0.03,
    dual_arm_kd=0.3,
    dual_arm_max_velocity=100.0,
    position_error_threshold=0.013,  # 15mm
    consecutive_frames_required=25,
    max_lost_frames=5,
    regression_threshold=0.06,  # 误差>100mm回退
)

# 阶段3: 夹持阶段
GRASPING_CONFIG = VisualServoStageConfig(
    stage_name="GRASPING",
    desired_pose=[0.0, 0.0, 0.0, 0.03, 0.015, 0.13],  # Z轴65mm
    dual_arm_offset=np.array([214.0, 0.0, 5.0, 0.0, 0.0, 0.0]),  # 最终间距210mm
    vs_lambda_0=4000.0,
    vs_lambda_inf=2.0,
    vs_lambda_prime_0=7000.0,
    vs_v_gain=2.5,
    dual_arm_kp=3.0,
    dual_arm_ki=0.03,
    dual_arm_kd=0.3,
    dual_arm_max_velocity=120.0,
    position_error_threshold=0.012,  # 10mm稳定
    consecutive_frames_required=10,
    max_lost_frames=5,
    regression_threshold=0.02,  # 误差>50mm回退
)

# 阶段4: 安全悬停阶段
SAFE_HOVERING_CONFIG = VisualServoStageConfig(
    stage_name="SAFE_HOVERING",
    desired_pose=[0.0, 0.0, 0.0, 0.03, 0.01, 0.20],  # Z=200mm,保持安全高度
    dual_arm_offset=np.array([250.0, 0.0, 0.0, 0.0, 0.0, 0.0]),  # 双臂间距增大到350mm
    vs_lambda_0=4000.0,
    vs_lambda_inf=1.0,
    vs_lambda_prime_0=8000.0,
    vs_v_gain=2.0,
    dual_arm_kp=4.0,
    dual_arm_ki=0.04,
    dual_arm_kd=0.3,
    dual_arm_max_velocity=150.0,
    position_error_threshold=0.01,  # 15mm
    consecutive_frames_required=10,  # 不自动前进,需要确认安全后手动切换
    max_lost_frames=10,
    regression_threshold=None,  # 不回退
)


# ---------------------- 搜索阶段的双臂协同配置 ----------------------
@dataclass
class SearchStageConfig:
    """搜索阶段配置"""

    stage_name: str  # 阶段名称
    dual_arm_offset: np.ndarray  # 双臂间距 [dx, dy, dz, drx, dry, drz]
    dual_arm_kp: float  # 双臂PID比例增益
    dual_arm_ki: float  # 双臂PID积分增益
    dual_arm_kd: float  # 双臂PID微分增益
    dual_arm_max_velocity: float  # 双臂最大速度


# 初始搜索配置 - 双臂打开较大间距,确保不会挤压小球
INITIAL_SEARCH_CONFIG = SearchStageConfig(
    stage_name="INITIAL_SEARCH",
    dual_arm_offset=np.array([250.0, 0.0, 0.0, 0.0, 0.0, 0.0]),  # 较大间距
    dual_arm_kp=4.0,
    dual_arm_ki=0.04,
    dual_arm_kd=0.3,
    dual_arm_max_velocity=200.0,
)

# 重新搜索配置 - 视觉伺服丢失后重新搜索,确保双臂重新打开
RE_SEARCH_CONFIG = SearchStageConfig(
    stage_name="RE_SEARCH",
    dual_arm_offset=np.array([250.0, 0.0, 0.0, 0.0, 0.0, 0.0]),  # 同样的大间距
    dual_arm_kp=4.0,
    dual_arm_ki=0.04,
    dual_arm_kd=0.3,
    dual_arm_max_velocity=150.0,
)


# ---------------------- 系统配置类 ----------------------


@dataclass
class SystemConfig:
    """系统配置类 - 统一管理所有配置参数"""

    # 机械臂配置
    master_ip: str = "192.168.10.123"
    slave_ip: str = "192.168.10.120"

    # 相机配置
    # d415
    camera_matrix: np.ndarray = field(
        default_factory=lambda: np.array(
            [
                [6.0155224126772464e02, 0.0, 4.3708527554719302e02],
                [0.0, 6.0181582540845011e02, 2.4993928048905320e02],
                [0.0, 0.0, 1.0],
            ]
        )
    )

    # d405
    # camera_matrix: np.ndarray = field(
    #     default_factory=lambda: np.array(
    #         [
    #             [433.318, 0.0, 417.618],
    #             [0.0, 433.085, 236.756],
    #             [0.0, 0.0, 1.0],
    #         ]
    #     )
    # )

    dist_coeffs: np.ndarray = field(
        default_factory=lambda: np.array(
            [
                7.5046785085588527e-02,
                2.9648880621593215e-01,
                2.9992776030325695e-03,
                2.7024529502518458e-04,
                -1.3935777329995309e00,
            ]
        )
    )

    # d405
    # dist_coeffs: np.ndarray = field(
    #     default_factory=lambda: np.array(
    #         [
    #             -0.500193,
    #             0.0549135,
    #             0.000715392,
    #             0.000903388,
    #             -0.017277,
    #         ]
    #     )
    # )

    # 手眼标定参数

    # d415
    hand_eye_params: List[float] = field(
        default_factory=lambda: [
            67.868,
            -35.776,
            -25.0,
            107.205,
            14.241,
            -19.639,
        ]
    )

    # d405
    # hand_eye_params: List[float] = field(
    #     default_factory=lambda: [
    #         -2.931,
    #         -103.321,
    #         -8.866,
    #         -175.496,
    #         18.931,
    #         -95.550,
    #     ]
    # )

    # 小球检测配置
    # ball_real_diameter: float = 60.0  # mm 绿色海绵球
    ball_real_diameter: float = 72.0  # mm 黄色匹克球
    detection_mode: str = "auto"
    scale_factor: float = 0.5
    min_area: int = 800
    min_circularity: float = 0.5
    min_radius: int = 20
    max_radius: int = 300
    # hsv_lower: Tuple[int, int, int] = (20, 100, 60)  # 绿色海绵球
    # hsv_upper: Tuple[int, int, int] = (50, 255, 255)

    hsv_lower: Tuple[int, int, int] = (15, 180, 80)  # 黄色匹克球
    hsv_upper: Tuple[int, int, int] = (180, 255, 255)

    # 搜索配置
    spiral_disk_radius: float = 0.15  # m
    spiral_search_speed: float = 0.05  # m/s
    spiral_pitch: float = 0.01  # m
    waypoint_tolerance: float = 0.01  # m
    initial_radius: float = 0.02  # m
    initial_search_center: np.array = field(
        default_factory=lambda: np.array(
            [0.30, -0.480, 0.300]
        )  # 这里其实设置的搜索起点。
    )

    # 控制参数
    control_dt: float = 0.017  # 控制周期
    max_search_time: float = 300.0  # s
    ball_detection_threshold: int = 10  # 帧数

    # 视觉伺服参数
    desired_pose: List[float] = field(
        default_factory=lambda: [0.0, 0.0, 0.0, 0.03, 0.0, 0.25]
    )
    vs_v_gain: float = 5.0
    vs_lambda_0: float = 1500.0
    vs_lambda_inf: float = 5.0
    vs_lambda_prime_0: float = 3000.0

    # UDP配置
    udp_port: int = 1050
    udp_ip: str = "192.168.10.255"

    # 双臂协同配置
    dual_arm_target_offset: np.ndarray = field(
        default_factory=lambda: np.array([300.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    )
    dual_arm_base_transform: np.ndarray = field(
        default_factory=lambda: np.array([1000.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    )
    dual_arm_kp: float = 4.0
    dual_arm_ki: float = 0.04
    dual_arm_kd: float = 0.4
    dual_arm_max_velocity: float = 150.0
    dual_arm_max_acceleration: float = 500.0
    dual_arm_deadzone: float = 2.0

    # 工具坐标偏置 (mm)
    master_tool_offset: np.ndarray = np.array([70.0, 0.0, 0.0])  # X正方向70mm
    slave_tool_offset: np.ndarray = np.array([-70.0, 0.0, 0.0])  # X负方向70mm

    # 安全抓取区域配置
    safe_zone_center_position: np.ndarray = field(
        default_factory=lambda: np.array([0.50, -0.470, 0.050])
    )  # 安全区域圆心位置 [x, y, z] (米)
    safe_zone_radius: float = 0.18  # 安全半径 (米), 180mm
    safe_zone_z_range: Optional[Tuple[float, float]] = (
        None  # Z轴范围 (z_min, z_max) (米), None表示不限制
    )
    safe_zone_safe_to_unsafe_frames: int = 3  # 安全→不安全需要连续确认的帧数
    safe_zone_unsafe_to_safe_frames: int = 5  # 不安全→安全需要连续确认的帧数
    safe_zone_enable_logging: bool = True  # 是否启用安全区域详细日志
    safe_zone_check_mode: SafeZoneCheckMode = (
        SafeZoneCheckMode.DUAL_ARM_ONLY
    )  # 安全检测模式

    def get_focal_length(self) -> float:
        """获取相机焦距"""
        return (self.camera_matrix[0, 0] + self.camera_matrix[1, 1]) / 2.0


# ====================== 系统状态定义 ======================


class SystemState(Enum):
    """系统顶层状态"""

    INITIALIZING = auto()  # 系统初始化
    IDLE = auto()  # 空闲等待
    SEARCHING = auto()  # 搜索小球
    VISUAL_SERVO = auto()  # 视觉伺服(接近+跟踪)
    FORCE_POSITION_CONTROL = auto()  # 力位混合控制 (新增)
    RESETTING = auto()  # 系统重置 (新增)
    WAITING = auto()  # 等待状态
    EMERGENCY_STOP = auto()  # 紧急停止
    ERROR = auto()  # 错误状态
    SHUTDOWN = auto()  # 准备关闭


class ControlMode(Enum):
    """控制模式枚举"""

    VELOCITY = "velocity"
    POSITION = "position"


class PathTrackingState(Enum):
    """路径跟踪状态"""

    STARTING = "starting"
    CRUISING = "cruising"
    ENDING = "ending"


class SearchMode(Enum):
    """搜索模式"""

    INITIAL_SEARCH = "initial"  # 首次搜索
    RE_SEARCH_LOST = "re_search"  # 视觉伺服丢失后重新搜索


# ====================== 状态机管理系统 ======================


class StateTransition:
    """状态转换类"""

    def __init__(
        self,
        from_state: SystemState,
        to_state: SystemState,
        condition: callable,
        action: callable = None,
    ):
        self.from_state = from_state
        self.to_state = to_state
        self.condition = condition
        self.action = action or (lambda: None)


class StateMachine:
    """状态机管理器"""

    def __init__(self, initial_state: SystemState):
        self.current_state = initial_state
        self.previous_state = None
        self.transitions: List[StateTransition] = []
        self.state_entry_time = time.time()
        self.logger = logging.getLogger("main.state_machine")

    def add_transition(self, transition: StateTransition):
        """添加状态转换规则"""
        self.transitions.append(transition)

    def update(self, context: Dict[str, Any]) -> bool:
        """更新状态机,返回是否发生状态改变"""
        for transition in self.transitions:
            if self.current_state == transition.from_state:
                try:
                    if transition.condition(context):
                        self.previous_state = self.current_state
                        self.current_state = transition.to_state
                        self.state_entry_time = time.time()

                        self.logger.info(
                            "[状态机] 状态转换: %s -> %s",
                            self.previous_state.name,
                            self.current_state.name,
                        )

                        # 执行转换动作
                        transition.action()
                        return True
                except Exception as e:
                    self.logger.error("[状态机] 状态转换检查失败: %s", e, exc_info=True)

        return False

    def get_state_duration(self) -> float:
        """获取当前状态持续时间"""
        return time.time() - self.state_entry_time

    def is_in_state(self, state: SystemState) -> bool:
        """检查是否在指定状态"""
        return self.current_state == state


# ====================== 异常处理系统 ======================


class SystemException(Exception):
    """系统异常基类"""

    pass


class RobotControlException(SystemException):
    """机械臂控制异常"""

    pass


class VisionException(SystemException):
    """视觉处理异常"""

    pass


class CommunicationException(SystemException):
    """通信异常"""

    pass


class ErrorHandler:
    """错误处理器"""

    def __init__(self, max_errors: int = 10, success_reset_threshold: int = 100):
        self.max_errors = max_errors
        self.error_count = 0
        self.error_history = deque(maxlen=50)
        self.success_count = 0  # 成功循环计数
        self.success_reset_threshold = (
            success_reset_threshold  # 连续成功多少次后重置错误计数
        )
        self.last_error_time = None  # 最后一次错误时间
        self.logger = logging.getLogger("main.error_handler")

    def handle_error(self, error: Exception, context: str = "") -> bool:
        """
        处理错误

        Returns:
            bool: True表示可以继续运行,False表示应该停止
        """
        self.error_count += 1
        self.success_count = 0  # 重置成功计数
        self.last_error_time = time.time()

        error_info = {
            "timestamp": time.time(),
            "error_type": type(error).__name__,
            "message": str(error),
            "context": context,
            "count": self.error_count,
        }
        self.error_history.append(error_info)

        self.logger.error(
            "[错误处理] (%d/%d) %s: %s",
            self.error_count,
            self.max_errors,
            context,
            error,
        )

        if self.error_count >= self.max_errors:
            self.logger.critical(
                "[错误处理] 连续错误次数达到上限 | 最大错误数=%d | 建议停止运行",
                self.max_errors,
            )
            return False

        return True

    def handle_success(self):
        """处理成功循环"""
        self.success_count += 1

        # 策略1:连续成功一定次数后重置错误计数
        if self.success_count >= self.success_reset_threshold:
            if self.error_count > 0:
                self.logger.info(
                    "[错误处理] 连续成功达到阈值,重置错误计数 | 成功次数=%d | 之前错误数=%d",
                    self.success_reset_threshold,
                    self.error_count,
                )
                self.error_count = 0
            self.success_count = 0

        # 策略2:距离上次错误超过一定时间后重置
        elif self.last_error_time and self.error_count > 0:
            time_since_last_error = time.time() - self.last_error_time
            if time_since_last_error > 300:  # 5分钟无错误
                self.logger.info(
                    "[错误处理] 长时间无错误,重置错误计数 | 时长=%.1f分钟 | 之前错误数=%d",
                    time_since_last_error / 60,
                    self.error_count,
                )
                self.error_count = 0

    def reset_error_count(self):
        """手动重置错误计数"""
        old_count = self.error_count
        self.error_count = 0
        self.success_count = 0
        self.last_error_time = None
        if old_count > 0:
            self.logger.info("[错误处理] 手动重置错误计数 | 之前错误数=%d", old_count)

    def get_error_stats(self) -> Dict[str, Any]:
        """获取错误统计信息"""
        if not self.error_history:
            return {"total_errors": 0, "error_types": {}}

        error_types = {}
        for error_info in self.error_history:
            error_type = error_info["error_type"]
            error_types[error_type] = error_types.get(error_type, 0) + 1

        # 计算错误率(过去一段时间内)
        recent_time = time.time() - 300  # 5分钟内
        recent_errors = [e for e in self.error_history if e["timestamp"] > recent_time]

        return {
            "total_errors": len(self.error_history),
            "current_count": self.error_count,
            "success_count": self.success_count,
            "error_types": error_types,
            "recent_errors": list(self.error_history)[-5:],  # 最近5个错误
            "recent_error_count": len(recent_errors),  # 近期错误数
            "last_error_time": self.last_error_time,
        }


# ====================== 日志配置系统 ======================


def setup_enhanced_logging() -> logging.Logger:
    """设置增强的日志系统"""

    formatter = colorlog.ColoredFormatter(
        fmt="%(log_color)s%(asctime)s.%(msecs)03d%(reset)s - %(name_log_color)s%(name)40s%(reset)s - %(levelname_log_color)s%(levelname)-7s%(reset)s - %(message_log_color)s%(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
        log_colors={
            "DEBUG": "cyan",
            "INFO": "green",
            "WARNING": "yellow",
            "ERROR": "red",
            "CRITICAL": "bold_red",
        },
        secondary_log_colors={
            "name": {
                "DEBUG": "blue",
                "INFO": "blue",
                "WARNING": "yellow",
                "ERROR": "red",
                "CRITICAL": "bold_red",
            },
            "levelname": {
                "DEBUG": "cyan",
                "INFO": "bold_green",
                "WARNING": "bold_yellow",
                "ERROR": "bold_red",
                "CRITICAL": "bold_red",
            },
            "message": {
                "DEBUG": "white",
                "INFO": "white",
                "WARNING": "white",
                "ERROR": "white",
                "CRITICAL": "white",
            },
        },
    )

    handler = colorlog.StreamHandler()
    handler.setFormatter(formatter)

    root_logger = logging.getLogger()
    root_logger.setLevel(logging.INFO)
    root_logger.handlers.clear()
    root_logger.addHandler(handler)

    return logging.getLogger(__name__)


# ====================== 螺旋搜索控制器 ======================


class SpiralSearchController:
    """螺旋搜索控制器 - 封装原有的OptimizedSpiralSearchGenerator"""

    def __init__(self, config: SystemConfig):
        self.config = config
        self.logger = logging.getLogger("main.search")

        # 搜索参数
        self.disk_radius = config.spiral_disk_radius
        self.search_speed = config.spiral_search_speed
        self.spiral_pitch = config.spiral_pitch
        self.waypoint_tolerance = config.waypoint_tolerance
        self.initial_radius = config.initial_radius
        self.initial_search_center = config.initial_search_center

        # 路径状态
        self.waypoints = []
        self.current_waypoint_index = 0
        self.is_active = False
        self.tracking_state = PathTrackingState.STARTING
        self.search_start_time = None

        # 搜索模式
        self.current_search_mode = SearchMode.INITIAL_SEARCH

        # 历史记录
        self.position_history = deque(maxlen=5)
        self.velocity_history = deque(maxlen=5)

        # 控制参数
        self.start_acceleration_time = 0.5
        self.end_deceleration_time = 0.5

    def generate_spiral_pattern(
        self,
        search_center: np.ndarray,
        current_position: np.ndarray,
        search_mode: SearchMode = SearchMode.INITIAL_SEARCH,
    ) -> List[np.ndarray]:
        """
        生成螺旋搜索模式

        Args:
            search_center: 搜索圆心坐标 [x, y, z] (m)
            current_position: 当前机械臂位置 [x, y, z] (m)
            search_mode: 搜索模式(INITIAL_SEARCH或RE_SEARCH_LOST)

        Returns:
            螺旋轨迹点列表
        """
        x_center, y_center, z_center = search_center
        x_curr, y_curr = current_position[0] / 1000, current_position[1] / 1000

        # 计算当前位置到圆心的距离(在XY平面上)
        dx = x_curr - x_center
        dy = y_curr - y_center
        current_radius = np.sqrt(dx**2 + dy**2)
        start_angle = np.arctan2(dy, dx)

        # 根据搜索模式决定起始半径
        if search_mode == SearchMode.RE_SEARCH_LOST:
            # 重新搜索时,总是从圆盘边缘开始,避免因当前位置靠近圆心导致搜索范围太小
            start_radius = self.disk_radius
            self.logger.info(
                "[搜索] 重新搜索模式 | 当前距圆心=%.3fm | 强制从边缘开始=%.3fm",
                current_radius,
                start_radius,
            )
        else:
            # 首次搜索时,基于当前位置,但不超过圆盘半径
            start_radius = min(
                max(current_radius, self.disk_radius * 0.8), self.disk_radius
            )
            self.logger.info(
                "[搜索] 首次搜索模式 | 当前距圆心=%.3fm | 起始半径=%.3fm",
                current_radius,
                start_radius,
            )

        waypoints = []
        theta = start_angle
        current_radius = start_radius

        # 从当前半径向内螺旋到中心
        while current_radius > self.initial_radius:
            x = x_center + current_radius * np.cos(theta)
            y = y_center + current_radius * np.sin(theta)
            z = z_center

            waypoints.append(np.array([x, y, z]))

            # 计算下一个点
            d_theta = self.spiral_pitch / current_radius if current_radius > 0 else 0.1
            theta += d_theta

            # 半径逐渐减小
            current_radius -= self.spiral_pitch / (2 * np.pi)
            current_radius = max(current_radius, self.initial_radius)

        # 最后到达圆心
        waypoints.append(np.array([x_center, y_center, z_center]))

        return waypoints

    def start_search(
        self,
        search_center: np.ndarray,
        current_position: np.ndarray,
        search_mode: SearchMode = SearchMode.INITIAL_SEARCH,
    ):
        """
        开始螺旋搜索

        Args:
            search_center: 搜索圆心位置(m)
            current_position: 当前机械臂位置(m)
            search_mode: 搜索模式
        """
        self.current_search_mode = search_mode
        self.waypoints = self.generate_spiral_pattern(
            search_center, current_position, search_mode
        )
        self.current_waypoint_index = 0
        self.is_active = True
        self.tracking_state = PathTrackingState.STARTING
        self.search_start_time = time.time()

        # 清理历史记录
        self.position_history.clear()
        self.velocity_history.clear()

        self.logger.info(
            "[搜索] 启动螺旋搜索 | 模式=%s | 圆心=(%.3f,%.3f,%.3f) | 当前位置=(%.3f,%.3f,%.3f) | 路径点=%d",
            search_mode.value,
            search_center[0],
            search_center[1],
            search_center[2],
            current_position[0],
            current_position[1],
            current_position[2],
            len(self.waypoints),
        )

    def get_current_search_mode(self) -> SearchMode:
        """获取当前搜索模式"""
        return self.current_search_mode

    def stop_search(self):
        """停止搜索"""
        self.is_active = False
        self.waypoints = []
        self.current_waypoint_index = 0
        self.tracking_state = PathTrackingState.STARTING
        self.search_start_time = None
        self.position_history.clear()
        self.velocity_history.clear()
        self.logger.info("[搜索] 螺旋搜索已停止")

    def update_feedback(
        self, current_position: np.ndarray, current_velocity: np.ndarray
    ):
        """更新反馈信息"""
        current_time = time.time()
        self.position_history.append((current_time, current_position.copy()))
        self.velocity_history.append((current_time, current_velocity.copy()))

        if not self.is_active or not self.waypoints:
            return

        # 检查路径点到达
        target_position = self.waypoints[self.current_waypoint_index]
        distance = np.linalg.norm(target_position - current_position)

        if distance <= self.waypoint_tolerance:
            self.current_waypoint_index += 1
            if self.current_waypoint_index >= len(self.waypoints):
                self.tracking_state = PathTrackingState.ENDING
                self.logger.info(
                    "[搜索] 螺旋搜索路径完成 | 已完成路径点=%d/%d",
                    self.current_waypoint_index,
                    len(self.waypoints),
                )
                # 路径完成,反转路径继续搜索(从圆心向外搜索)
                self.logger.info("[搜索] 一轮搜索完成,反转路径继续搜索")
                self.waypoints.reverse()
                self.current_waypoint_index = 0
                self.tracking_state = PathTrackingState.STARTING
                self.search_start_time = time.time()

        # 更新跟踪状态
        if self.tracking_state == PathTrackingState.STARTING:
            if (
                self.search_start_time
                and (current_time - self.search_start_time)
                >= self.start_acceleration_time
            ):
                self.tracking_state = PathTrackingState.CRUISING
                self.logger.info(
                    "[搜索] 进入巡航阶段 | 加速时长=%.2fs", self.start_acceleration_time
                )

    def get_velocity_command(
        self, current_position: np.ndarray, current_velocity: np.ndarray
    ) -> Optional[np.ndarray]:
        """获取速度指令"""
        if not self.is_active or not self.waypoints:
            return None

        self.update_feedback(current_position, current_velocity)

        target_position = self.waypoints[self.current_waypoint_index]

        direction = target_position - current_position
        distance = np.linalg.norm(direction)

        if distance <= 0:
            return np.zeros(6)

        velocity_direction = direction / distance
        current_time = time.time()

        # 计算目标速度
        if self.tracking_state == PathTrackingState.STARTING:
            if self.search_start_time:
                elapsed_time = current_time - self.search_start_time
                progress = min(elapsed_time / self.start_acceleration_time, 1.0)
                desired_speed = self.search_speed * (3 * progress**2 - 2 * progress**3)
            else:
                desired_speed = 0.0
        elif self.tracking_state == PathTrackingState.CRUISING:
            desired_speed = self.search_speed
        elif self.tracking_state == PathTrackingState.ENDING:
            if self.current_waypoint_index >= len(self.waypoints):
                desired_speed = 0.0
            else:
                desired_speed = self.search_speed * 0.5
        else:
            desired_speed = self.search_speed

        # 生成速度指令
        if desired_speed > 0.001:
            vx, vy, vz = velocity_direction * desired_speed * 1000  # m/s -> mm/s
        else:
            vx, vy, vz = 0, 0, 0

        return np.array([vx, vy, vz, 0.0, 0.0, 0.0])

    def is_searching(self) -> bool:
        """检查是否正在搜索"""
        return self.is_active

    def get_progress(self) -> Tuple[float, int, int]:
        """获取搜索进度"""
        if not self.waypoints:
            return 0.0, 0, 0

        progress = (self.current_waypoint_index / len(self.waypoints)) * 100
        return (
            min(progress, 100.0),
            self.current_waypoint_index + 1,
            len(self.waypoints),
        )


# ====================== 多阶段视觉伺服控制器 ======================


class MultiStageVisualServoController:
    """多阶段视觉伺服控制器"""

    def __init__(self, config: SystemConfig):
        self.config = config
        self.logger = logging.getLogger("main.visual_servo")

        # 三阶段配置
        self.stage_configs = {
            VisualServoStage.APPROACH: APPROACH_CONFIG,
            VisualServoStage.FINE_ADJUST: FINE_ADJUST_CONFIG,
            VisualServoStage.GRASPING: GRASPING_CONFIG,
            VisualServoStage.SAFE_HOVERING: SAFE_HOVERING_CONFIG,
        }

        # 当前阶段
        self.current_stage = VisualServoStage.APPROACH
        self.stage_entry_time = None
        self.previous_stage_before_safety = None  # 记录进入安全悬停前的阶段

        # 阶段转换计数
        self.stage_transition_counter = 0
        self.regression_wait_counter = 0  # 回退等待计数器
        self.target_lost_frames = 0  # 目标丢失帧数

        # 卡尔曼滤波器
        self.ball_filter = AdaptiveKalmanFilter(dt=config.control_dt)
        self.filter_initialized = False

        # 伺服状态
        self.servo_start_time = None
        self.initial_error = None
        self.initialized = False

        # 滤波后的位姿
        self.filtered_position = None
        self.filtered_rotation = None

        # 上一次的平移误差(用于回退判定)
        self.last_translation_error = None

        self.logger.info("[多阶段伺服] 多阶段视觉伺服控制器已初始化")

    def initialize_filter(self, position: np.ndarray, rotation: np.ndarray):
        """初始化卡尔曼滤波器"""
        ball_tvec = position.reshape(3, 1)
        ball_rvec = rotation.reshape(3, 1)

        self.ball_filter.initialize(ball_tvec, ball_rvec)
        self.filter_initialized = True
        self.logger.info("[多阶段伺服] 卡尔曼滤波器已初始化")

    def update_filter(
        self, position: np.ndarray, rotation: np.ndarray, confidence: float = 1.0
    ):
        """更新卡尔曼滤波器"""
        if not self.filter_initialized:
            self.initialize_filter(position, rotation)
            return

        ball_tvec = position.reshape(3, 1)
        ball_rvec = rotation.reshape(3, 1)

        self.ball_filter.predict()
        self.ball_filter.update(ball_tvec, ball_rvec, confidence=confidence)

        filtered_tvec, filtered_rvec = self.ball_filter.get_filtered_pose()
        self.filtered_position = filtered_tvec.flatten()
        self.filtered_rotation = filtered_rvec.flatten()

    def update_stage(self, camera_position: np.ndarray, ball_detected: bool) -> bool:
        """
        更新阶段,返回是否发生转换

        Args:
            camera_position: 相机坐标系下的位置 [x, y, z] (mm)
            ball_detected: 是否检测到球

        Returns:
            bool: 是否发生阶段转换
        """
        current_config = self.stage_configs[self.current_stage]

        # 处理目标丢失
        if not ball_detected:
            self.target_lost_frames += 1
            action = self._handle_target_loss()
            if action == "RESET_STAGE":
                return self._reset_to_approach()
            return False
        else:
            self.target_lost_frames = 0

        # 计算平移误差
        current_tvec = camera_position / 1000.0  # mm -> m
        desired_tvec = np.array(current_config.desired_pose[3:])
        t_error = np.linalg.norm(current_tvec - desired_tvec)

        # 保存当前误差用于回退判定
        self.last_translation_error = t_error
        logger.debug(
            "[多阶段伺服] 当前平移误差: %.3fm | 上次误差: %.3fm",
            t_error,
            (
                self.last_translation_error
                if self.last_translation_error is not None
                else 0.0
            ),
        )

        # 前进判定
        if t_error < current_config.position_error_threshold:
            self.stage_transition_counter += 1
            self.regression_wait_counter = 0  # 重置回退计数

            if (
                self.stage_transition_counter
                >= current_config.consecutive_frames_required
            ):
                return self._advance_stage()
        else:
            self.stage_transition_counter = 0

        # 回退判定 (短暂等待策略)
        if current_config.regression_threshold is not None:
            if t_error > current_config.regression_threshold:
                self.regression_wait_counter += 1
                if self.regression_wait_counter >= 5:  # 等待5帧确认
                    self.logger.warning(
                        "[多阶段伺服] 误差持续增大,触发回退 | 当前阶段=%s | 误差=%.3fm | 阈值=%.3fm",
                        self.current_stage.value,
                        t_error,
                        current_config.regression_threshold,
                    )
                    return self._regress_stage()
            else:
                self.regression_wait_counter = 0  # 重置回退计数

        return False

    def update_stage_with_safety(
        self, camera_position: np.ndarray, ball_detected: bool, safe_status: dict
    ) -> bool:
        """
        更新阶段(含安全检查),返回是否发生转换

        Args:
            camera_position: 相机坐标系下的位置 [x, y, z] (mm)
            ball_detected: 是否检测到球
            safe_status: 安全区域检查结果字典

        Returns:
            bool: 是否发生阶段转换
        """
        # 1. 检查是否需要切换到SAFE_HOVERING
        if safe_status.get("confirmed_unsafe", False):
            if self.current_stage != VisualServoStage.SAFE_HOVERING:
                self.logger.warning(
                    "[多阶段伺服] 检测到不安全区域,切换到SAFE_HOVERING | 当前阶段=%s",
                    self.current_stage.value,
                )
                # 保存当前阶段以便恢复
                self.previous_stage_before_safety = self.current_stage
                self._switch_to_stage(VisualServoStage.SAFE_HOVERING)
                return True
            return False

        # 2. 如果在SAFE_HOVERING且确认安全,返回APPROACH
        if self.current_stage == VisualServoStage.SAFE_HOVERING:
            if safe_status.get("confirmed_safe", False):
                self.logger.info("[多阶段伺服] 确认安全区域,从SAFE_HOVERING返回")
                # 尝试恢复到之前的阶段
                target_stage = (
                    self.previous_stage_before_safety
                    if self.previous_stage_before_safety
                    else VisualServoStage.APPROACH
                )
                self.logger.info(
                    "[多阶段伺服] 恢复阶段: %s -> %s",
                    self.current_stage.value,
                    target_stage.value,
                )
                self._switch_to_stage(target_stage)
                self.previous_stage_before_safety = None
                return True
            # 仍在不安全区域或未确认,保持SAFE_HOVERING
            return False

        # 3. 正常的阶段更新逻辑
        return self.update_stage(camera_position, ball_detected)

    def _advance_stage(self) -> bool:
        """前进到下一阶段"""
        stage_order = [
            VisualServoStage.APPROACH,
            VisualServoStage.FINE_ADJUST,
            VisualServoStage.GRASPING,
            VisualServoStage.CONVERGED,
        ]

        current_idx = stage_order.index(self.current_stage)
        if current_idx < len(stage_order) - 1:
            new_stage = stage_order[current_idx + 1]
            self._switch_to_stage(new_stage)
            return True
        return False

    def _regress_stage(self) -> bool:
        """回退到上一阶段"""
        stage_order = [
            VisualServoStage.APPROACH,
            VisualServoStage.FINE_ADJUST,
            VisualServoStage.GRASPING,
        ]

        current_idx = stage_order.index(self.current_stage)
        if current_idx > 0:
            new_stage = stage_order[current_idx - 1]
            self._switch_to_stage(new_stage)
            self.regression_wait_counter = 0  # 重置回退计数
            return True
        return False

    def _reset_to_approach(self) -> bool:
        """重置到APPROACH阶段"""
        if self.current_stage != VisualServoStage.APPROACH:
            self._switch_to_stage(VisualServoStage.APPROACH)
            return True
        return False

    def _switch_to_stage(self, new_stage: VisualServoStage):
        """切换到指定阶段"""
        old_stage = self.current_stage
        self.current_stage = new_stage
        self.stage_entry_time = time.time()
        self.stage_transition_counter = 0
        self.regression_wait_counter = 0

        # CONVERGED 是终止状态,不需要配置参数
        if new_stage == VisualServoStage.CONVERGED:
            self.logger.info(
                "[多阶段伺服] 阶段切换: %s -> %s (视觉伺服收敛完成,准备进入力控)",
                old_stage.value,
                new_stage.value,
            )
            # 注意: EMI退出逻辑将在主系统的 exit_visual_servo_mode() 中执行
            # 此处只做阶段标记,实际的EMI关闭会在状态机转换到FORCE_POSITION_CONTROL时触发
            self.logger.info(
                "[多阶段伺服] CONVERGED阶段已标记,等待系统退出视觉伺服模式"
            )
            return

        # 其他阶段需要从配置中读取参数
        if new_stage not in self.stage_configs:
            self.logger.error("[多阶段伺服] 阶段配置不存在: %s", new_stage.value)
            return

        config = self.stage_configs[new_stage]

        # 更新系统配置中的参数
        self.config.desired_pose = config.desired_pose
        self.config.vs_lambda_0 = config.vs_lambda_0
        self.config.vs_lambda_inf = config.vs_lambda_inf
        self.config.vs_lambda_prime_0 = config.vs_lambda_prime_0
        self.config.vs_v_gain = config.vs_v_gain

        self.logger.info(
            "[多阶段伺服] 阶段切换: %s -> %s | 双臂间距=%.1fmm | lambda_0=%.1f | 误差阈值=%.1fmm",
            old_stage.value,
            new_stage.value,
            config.dual_arm_offset[0],
            config.vs_lambda_0,
            config.position_error_threshold * 1000,
        )

    def _handle_target_loss(self) -> str:
        """
        处理目标丢失,返回动作

        Returns:
            str: "CONTINUE" | "RESET_STAGE"
        """
        current_config = self.stage_configs[self.current_stage]

        if self.target_lost_frames <= current_config.max_lost_frames:
            return "CONTINUE"  # 在容忍范围内,继续当前状态

        # 超过容忍度
        self.logger.warning(
            "[多阶段伺服] 目标丢失超过容忍度 | 阶段=%s | 丢失帧数=%d | 最大=%d",
            self.current_stage.value,
            self.target_lost_frames,
            current_config.max_lost_frames,
        )

        # 根据阶段决定动作
        if self.current_stage == VisualServoStage.APPROACH:
            return "RESET_STAGE"  # 已经在APPROACH,无需重置
        else:
            # FINE_ADJUST和GRASPING阶段回退到APPROACH
            return "RESET_STAGE"

    def get_current_stage_info(self) -> Dict[str, Any]:
        """获取当前阶段信息"""
        # CONVERGED 阶段没有配置,返回简化信息
        if self.current_stage == VisualServoStage.CONVERGED:
            return {
                "stage": self.current_stage.value,
                "transition_progress": "N/A",
                "dual_arm_offset": 0.0,
                "error_threshold": 0.0,
                "translation_error": 0.0,
                "target_lost_frames": self.target_lost_frames,
            }

        # 其他阶段正常获取配置
        if self.current_stage not in self.stage_configs:
            return {
                "stage": self.current_stage.value,
                "transition_progress": "N/A",
                "dual_arm_offset": 0.0,
                "error_threshold": 0.0,
                "translation_error": 0.0,
                "target_lost_frames": self.target_lost_frames,
            }

        config = self.stage_configs[self.current_stage]
        return {
            "stage": self.current_stage.value,
            "transition_progress": f"{self.stage_transition_counter}/{config.consecutive_frames_required}",
            "dual_arm_offset": config.dual_arm_offset[0],
            "error_threshold": config.position_error_threshold * 1000,  # m -> mm
            "translation_error": (
                self.last_translation_error * 1000
                if self.last_translation_error is not None
                else 0.0
            ),  # m -> mm
            "target_lost_frames": self.target_lost_frames,
        }

    def compute_servo_command(
        self,
        current_pose: np.ndarray,
        camera_position: np.ndarray,
        camera_rotation: np.ndarray,
    ) -> Optional[np.ndarray]:
        """计算视觉伺服控制指令"""
        try:
            # 初始化伺服
            if not self.initialized:
                current_rvec = camera_rotation.reshape(3, 1)
                current_tvec = camera_position / 1000  # mm -> m

                self.initial_error = compute_initial_pose_error(
                    current_rvec, current_tvec, desired_pose=self.config.desired_pose
                )
                logger.info(f"compute_initial_pose_error: {self.config.desired_pose}")
                self.initialized = True
                self.servo_start_time = time.time()
                self.stage_entry_time = time.time()
                self.logger.info(
                    "[多阶段伺服] 视觉伺服已初始化 | 初始阶段=%s | 初始误差=%.4f",
                    self.current_stage.value,
                    (
                        np.linalg.norm(self.initial_error)
                        if self.initial_error is not None
                        else 0.0
                    ),
                )

            if self.initial_error is None:
                return None

            # 计算时间
            t = (time.time() - self.servo_start_time) if self.servo_start_time else 0.0

            # 计算速度命令
            current_rvec = camera_rotation.reshape(3, 1)
            current_tvec = camera_position / 1000

            cam_v, cam_w = compute_pbvs_velocity_continue_sequence(
                current_rvec,
                current_tvec,
                desired_pose=self.config.desired_pose,
                v_gain=self.config.vs_v_gain,
                lambda_0=self.config.vs_lambda_0,
                lambda_inf=self.config.vs_lambda_inf,
                lambda_prime_0=self.config.vs_lambda_prime_0,
                iniError=self.initial_error,
                t=t,
            )

            # 组合成6D速度向量
            v_cam = np.concatenate([cam_v, cam_w])

            # 坐标转换:相机系 -> 基坐标系
            v_base = transform_velocity_cam2base(
                v_cam, current_pose, self.config.hand_eye_params
            )

            # 应用系数
            v_coefficient = np.array([1.0, 1.0, 0.6, 0.0, 0.0, 0.0])
            v_command = np.array(v_base) * v_coefficient

            # 格式化速度指令输出
            v_cmd_clean = [float(f"{x:.3f}") for x in v_command[:6]]
            self.logger.info(
                "[多阶段伺服] 阶段=%s | 速度指令 | vx=%.3f | vy=%.3f | vz=%.3f | wx=%.3f | wy=%.3f | wz=%.3f mm/s",
                self.current_stage.value,
                v_cmd_clean[0],
                v_cmd_clean[1],
                v_cmd_clean[2],
                v_cmd_clean[3],
                v_cmd_clean[4],
                v_cmd_clean[5],
            )

            return v_command

        except Exception as e:
            self.logger.error("[多阶段伺服] 视觉伺服计算错误: %s", e, exc_info=True)
            return None

    def reset(self):
        """重置伺服状态"""
        self.initialized = False
        self.servo_start_time = None
        self.initial_error = None
        self.filter_initialized = False
        self.filtered_position = None
        self.filtered_rotation = None
        self.current_stage = VisualServoStage.APPROACH
        self.stage_entry_time = None
        self.stage_transition_counter = 0
        self.regression_wait_counter = 0
        self.target_lost_frames = 0
        self.last_translation_error = None
        self.previous_stage_before_safety = None
        self.logger.info("[多阶段伺服] 视觉伺服状态已重置,回到APPROACH阶段")


# ====================== 力位控制控制器 ======================


class ForceControlController:
    """
    力位控制控制器 - 管理力控阶段流转

    根据设计文档实现:
    - PREPARING: 准备阶段(退出视觉伺服)
    - GRASPING: 力控夹持(带10秒超时保护)
    - TRANSPORTING: EMG协同运输
    - RELEASING: 释放小球(带5秒超时保护)
    - COMPLETED: 完成
    """

    def __init__(self, config: SystemConfig):
        self.config = config
        self.logger = logging.getLogger("main.force_ctrl")

        # 当前阶段
        self.current_stage = ForceControlStage.PREPARING
        self.stage_entry_time = None

        # 超时配置 (根据设计文档)
        self.grasp_timeout = 1.5  # 夹持超时1.5秒
        self.release_timeout = 2.0  # 释放超时5秒
        self.preparing_wait_time = 0.5  # 准备阶段等待时间

        # 机械臂引用 (延迟设置)
        self.robot_master = None
        self.robot_slave = None
        self.force_controller = None

        # 固定放置位置
        # 375.000, -250.0, 430.0, 56.128, 178.667, -124.502, 25
        self.fixed_release_position_1 = Location(
            375.000, -250.0, 430.0, 56.128, 178.667, -124.502, 294
        )

        self.fixed_release_position_2 = Location(
            370.000, -150.0, 400.0, 56.128, 178.667, -124.502, 294
        )

        # 状态标志
        self.is_initialized = False
        self.grasp_success = False
        self.transport_complete = False
        self.release_success = False
        self.grasp_timeout_occurred = False  # 夹持超时标志
        self.grasp_balllost_occurred = False  # 协同过程小球掉落标志

        self.logger.info("[力控控制器] 力位控制控制器已创建")

    def set_robots(self, robot_master, robot_slave, force_controller=None):
        """设置机械臂引用"""
        self.robot_master = robot_master
        self.robot_slave = robot_slave
        self.force_controller = force_controller
        self.is_initialized = True
        self.logger.info("[力控控制器] 机械臂引用已设置")

    def reset(self):
        """重置力控状态"""
        self.current_stage = ForceControlStage.PREPARING
        self.stage_entry_time = None
        self.grasp_success = False
        self.transport_complete = False
        self.release_success = False
        self.grasp_timeout_occurred = False  # 重置超时标志
        self.grasp_balllost_occurred = False  # 协同过程小球掉落标志
        self._preparing_emi_closed = False  # 重置EMI关闭标志
        self._grasping_force_configured = False  # 重置力控配置标志
        self._transporting_started = False  # 重置运输标志
        self._releasing_force_configured = False  # 重置释放力控标志
        self.logger.info("[力控控制器] 力控状态已重置")

    def start(self):
        """开始力控流程"""
        self.reset()
        self.stage_entry_time = time.time()
        self.logger.info("[力控控制器] 力控流程已启动 | 初始阶段=PREPARING")

    async def update(self) -> Dict[str, Any]:
        """
        更新力控状态机

        在主循环中调用此方法来处理子状态流转和超时检查。

        Returns:
            dict: {
                'stage_changed': bool,  # 阶段是否变化
                'completed': bool,      # 是否完成
                'error': str or None,   # 错误信息
                'current_stage': str    # 当前阶段
            }
        """
        if not self.is_initialized:
            return {
                "stage_changed": False,
                "completed": False,
                "error": "力控控制器未初始化",
                "current_stage": self.current_stage.value,
            }

        if self.stage_entry_time is None:
            self.stage_entry_time = time.time()

        elapsed = time.time() - self.stage_entry_time

        # 根据当前阶段执行对应逻辑
        try:
            if self.current_stage == ForceControlStage.PREPARING:
                return await self._handle_preparing_stage(elapsed)

            elif self.current_stage == ForceControlStage.GRASPING:
                return await self._handle_grasping_stage(elapsed)

            elif self.current_stage == ForceControlStage.TRANSPORTING:
                return await self._handle_transporting_stage(elapsed)

            elif self.current_stage == ForceControlStage.RELEASING:
                return await self._handle_releasing_stage(elapsed)

            elif self.current_stage == ForceControlStage.COMPLETED:
                return {
                    "stage_changed": False,
                    "completed": True,
                    "error": None,
                    "current_stage": self.current_stage.value,
                }

        except TimeoutError as te:
            # EMG超时错误需要终止程序，重新抛出
            self.logger.error("[力控控制器] EMG超时错误: %s", te)
            raise  # 重新抛出，让外层处理
        except Exception as e:
            self.logger.error("[力控控制器] 阶段处理错误: %s", e, exc_info=True)
            return {
                "stage_changed": False,
                "completed": False,
                "error": str(e),
                "current_stage": self.current_stage.value,
            }

        return {
            "stage_changed": False,
            "completed": False,
            "error": None,
            "current_stage": self.current_stage.value,
        }

    async def _handle_preparing_stage(self, elapsed: float) -> Dict[str, Any]:
        """
        处理PREPARING阶段 - 退出视觉伺服

        流程:
        1. 发送零速度指令
        2. 关闭EMI模式
        3. 初始化力控器
        4. 设置夹持力控参数
        5. 断开/重连SDK
        """
        self.logger.info(
            "[力控控制器] PREPARING阶段 | 已耗时=%.2fs",
            elapsed,
        )

        # 第一次进入PREPARING阶段时,执行EMI退出流程
        if not hasattr(self, "_preparing_emi_closed"):
            self._preparing_emi_closed = False

        if not self._preparing_emi_closed:
            try:
                self.logger.info("[力控控制器] 开始退出EMI控制模式")

                # 1. 发送零速度指令
                zero_velocity = [0.0] * 12
                self.robot_master.send_velocity_command(
                    zero_velocity, self.config.control_dt
                )
                self.robot_slave.send_velocity_command(
                    zero_velocity, self.config.control_dt
                )
                self.logger.info("[力控控制器] 已发送零速度指令")

                # 2. 关闭EMI模式(带重试机制)
                max_retries = 3

                # 关闭Master EMI
                for attempt in range(1, max_retries + 1):
                    try:
                        # self.robot_master.robot.EMIStop()
                        # await trio.sleep(0.01)
                        self.robot_master.robot.emi_end()

                        self.robot_master.emi_mode_enabled = False
                        self.logger.info(
                            "[力控控制器] Master EMI模式已关闭 | 尝试次数=%d", attempt
                        )
                        break
                    except Exception as e:
                        if attempt < max_retries:
                            self.logger.warning(
                                "[力控控制器] Master EMI关闭失败,重试中 | 尝试=%d/%d | 错误=%s",
                                attempt,
                                max_retries,
                                e,
                            )
                            await trio.sleep(0.01)
                        else:
                            self.logger.error(
                                "[力控控制器] Master EMI关闭失败(所有重试均失败) | 错误=%s",
                                e,
                                exc_info=True,
                            )
                            raise

                # 关闭Slave EMI
                for attempt in range(1, max_retries + 1):
                    try:
                        # self.robot_slave.robot.EMIStop()
                        # await trio.sleep(0.01)
                        self.robot_slave.robot.emi_end()

                        self.robot_slave.emi_mode_enabled = False
                        self.logger.info(
                            "[力控控制器] Slave EMI模式已关闭 | 尝试次数=%d", attempt
                        )
                        break
                    except Exception as e:
                        if attempt < max_retries:
                            self.logger.warning(
                                "[力控控制器] Slave EMI关闭失败,重试中 | 尝试=%d/%d | 错误=%s",
                                attempt,
                                max_retries,
                                e,
                            )
                            await trio.sleep(0.01)
                        else:
                            self.logger.error(
                                "[力控控制器] Slave EMI关闭失败(所有重试均失败) | 错误=%s",
                                e,
                                exc_info=True,
                            )
                            raise

                self._preparing_emi_closed = True
                self.logger.info("[力控控制器] EMI控制模式退出完成")

            except Exception as e:
                self.logger.error("[力控控制器] EMI退出失败: %s", e, exc_info=True)
                return {
                    "stage_changed": False,
                    "completed": False,
                    "error": f"EMI退出失败: {str(e)}",
                    "current_stage": self.current_stage.value,
                }

        # EMI关闭后,等待准备时间再切换到下一阶段
        if elapsed >= self.preparing_wait_time or self._preparing_emi_closed:
            self._switch_to_stage(ForceControlStage.GRASPING)
            return {
                "stage_changed": True,
                "completed": False,
                "error": None,
                "current_stage": self.current_stage.value,
            }

        return {
            "stage_changed": False,
            "completed": False,
            "error": None,
            "current_stage": self.current_stage.value,
        }

    async def _handle_grasping_stage(self, elapsed: float) -> Dict[str, Any]:
        """
        处理GRASPING阶段 - 力控夹持

        带超时保护: 若开启力控后10秒内未达到阈值,记录错误
        """
        self.logger.info(
            "[力控控制器] GRASPING阶段 | 已耗时=%.2fs | 超时=%.2fs",
            elapsed,
            self.grasp_timeout,
        )

        # 第一次进入GRASPING阶段时,执行力控设置
        if not hasattr(self, "_grasping_force_configured"):
            self._grasping_force_configured = False

        if not self._grasping_force_configured:
            try:
                self.logger.info("[力控控制器] 开始配置力控参数")

                # 1. SDK 释放权限 (Slave不参与力控,释放控制权)
                self.robot_slave.ctrl.reset_robots()
                self.logger.info("[重置状态] Reset Slave Robots...")

                self.robot_slave.ctrl.logout()
                self.logger.info("[力控控制器] Slave SDK 权限已释放")

                # 2. Master 设置力位混合参数
                _sdk_set_force_mode_param(
                    self.robot_master.robot,
                    frame=1,
                    selector=[False, False, False, False, False, False],
                    wrench=[10.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向15N
                    limit=[20.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向20mm/s
                    source=1,
                    time=0,
                    method=1,
                    distance=0.0,
                )
                self.logger.info(
                    "[力控控制器] 力控参数已设置 | 坐标系=%d | 力目标=%s | 速度限制=%s",
                    1,
                    [10.0, 0.0, 0.0],
                    [20.0, 0.0, 0.0],
                )

                # 3. 启用力控模式
                _sdk_set_force_mode(self.robot_master.robot, True)
                self.logger.info("[力控控制器] 力控模式已启用")

                self._grasping_force_configured = True

            except Exception as e:
                self.logger.error("[力控控制器] 力控配置失败: %s", e, exc_info=True)
                return {
                    "stage_changed": False,
                    "completed": False,
                    "error": f"力控配置失败: {str(e)}",
                    "current_stage": self.current_stage.value,
                }

        # 超时检查
        if elapsed >= self.grasp_timeout:
            self.logger.warning(
                "[力控控制器] 夹持超时 | 已耗时=%.2fs | 超时阈值=%.2fs | 回退到搜索状态",
                elapsed,
                self.grasp_timeout,
            )

            # 设置超时标志，触发状态机回退到SEARCHING
            self.grasp_timeout_occurred = True

            # 尝试安全关闭力控模式
            try:

                # 先设置力为0
                _sdk_set_force_mode_param(
                    self.robot_master.robot,
                    frame=1,
                    selector=[False, False, False, False, False, False],
                    wrench=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # 所有力设为0
                    limit=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    source=1,
                    time=0,
                    method=1,
                    distance=0.0,
                )

                _sdk_set_force_mode(self.robot_master.robot, False)
                self.logger.info("[力控控制器] 力控模式已关闭（超时处理）")
            except Exception as e:
                self.logger.warning("[力控控制器] 关闭力控模式失败: %s", e)

            return {
                "stage_changed": False,
                "completed": False,
                "error": "夹持超时,系统将回退到搜索状态",
                "current_stage": self.current_stage.value,
            }

        # 检查力传感器反馈
        is_grasping = False

        try:
            cue_force = self.robot_master.get_current_tcpforce()
            if cue_force is not None:
                self.logger.info(
                    "[力控控制器 - 力反馈] Fx=%.3f, Fy=%.3f, Fz=%.3f, Mx=%.3f, My=%.3f, Mz=%.3f",
                    cue_force[0],
                    cue_force[1],
                    cue_force[2],
                    cue_force[3],
                    cue_force[4],
                    cue_force[5],
                )
                if cue_force[0] >= 9:
                    is_grasping = True
                    # Master 设置力位混合参数
                    _sdk_set_force_mode_param(
                        self.robot_master.robot,
                        frame=1,
                        selector=[False, False, False, False, False, False],
                        wrench=[10, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向18N
                        limit=[20.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向20mm/s
                        source=1,
                        time=0,
                        method=1,
                        distance=0.0,
                    )
                    self.logger.info(
                        "[力控控制器] 力控参数已设置 | 坐标系=%d | 力目标=%s | 速度限制=%s",
                        1,
                        [10, 0.0, 0.0],
                        [20.0, 0.0, 0.0],
                    )
            else:
                self.logger.debug("[力控控制器 - 力反馈] 无力反馈数据")

        except Exception as e:
            self.logger.error("[力控控制器] 获取力反馈失败: %s", e, exc_info=True)

        # 目前简化为等待一定时间后自动切换
        if is_grasping:
            self.grasp_success = True

            self._switch_to_stage(ForceControlStage.TRANSPORTING)
            return {
                "stage_changed": True,
                "completed": False,
                "error": None,
                "current_stage": self.current_stage.value,
            }

        return {
            "stage_changed": False,
            "completed": False,
            "error": None,
            "current_stage": self.current_stage.value,
        }

    async def _handle_transporting_stage(self, elapsed: float) -> Dict[str, Any]:
        """
        处理TRANSPORTING阶段 - EMG协同运输

        流程:
        1. 启动EMG模式
        2. MoveL到目标位置
        3. 退出EMG模式
        4. 切换到RELEASING
        """
        self.logger.info("[力控控制器] TRANSPORTING阶段 | 已耗时=%.2fs", elapsed)

        # 第一次进入TRANSPORTING阶段时,执行EMG运输流程
        if not hasattr(self, "_transporting_started"):
            self._transporting_started = False

        if not self._transporting_started:
            try:
                self.logger.info("[力控控制器] 开始EMG协同运输")

                # 1. Master进入EMG模式(带超时检测)
                emg_timeout = 5.0  # EMG启动超时时间(秒)
                emg_start_time = time.time()

                try:
                    _sdk_emg_cmd(self.robot_master.robot, 1, self.config.slave_ip)
                    await trio.sleep(0.1)

                    # 检查第一步超时
                    if time.time() - emg_start_time > emg_timeout:
                        raise TimeoutError(f"EMG指令(1) 超时: 已耗时 {time.time() - emg_start_time:.2f}秒")

                    _sdk_emg_cmd(self.robot_master.robot, 2)
                    await trio.sleep(0.1)

                    # 检查第二步超时
                    if time.time() - emg_start_time > emg_timeout:
                        raise TimeoutError(f"EMG指令(2) 超时: 已耗时 {time.time() - emg_start_time:.2f}秒")

                    self.logger.info("[力控控制器] Master EMG模式已启动 | 耗时=%.2fs", time.time() - emg_start_time)

                except TimeoutError as te:
                    self.logger.error("[力控控制器] Master EMG启动超时: %s", te)
                    raise  # 重新抛出，让外层处理
                except Exception as e:
                    self.logger.error("[力控控制器] Master EMG启动失败: %s", e)
                    raise

                # 2. Master 设置力位混合参数
                _sdk_set_force_mode_param(
                    self.robot_master.robot,
                    frame=1,
                    selector=[False, False, False, False, False, False],
                    wrench=[10.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向17N
                    limit=[30.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向20mm/s
                    source=1,
                    time=0,
                    method=1,
                    distance=0.0,
                )
                self.logger.info(
                    "[力控控制器] 力控参数已设置 | 坐标系=%d | 力目标=%s | 速度限制=%s",
                    1,
                    [10.0, 0.0, 0.0],
                    [20.0, 0.0, 0.0],
                )

                # 3. 设置速度并移动到目标位置
                self.robot_master.robot.set_speed(15)
                self.logger.info("[力控控制器] 速度已设置为10%%")

                # 4. 协同运动
                self.logger.info("[协同动作] 开始协同运动 到下料点 1")
                self.robot_master.robot.move_l(self.fixed_release_position_1)
                self.logger.info(
                    "[力控控制器] MoveL指令已发送 | 目标位置=(%.3f, %.3f, %.3f)",
                    self.fixed_release_position_1.x,
                    self.fixed_release_position_1.y,
                    self.fixed_release_position_1.z,
                )

                # ✅ 检测点1：判断小球是否掉落，若掉落，则回退
                try:
                    cue_force = self.robot_master.get_current_tcpforce()
                    if cue_force is not None:
                        self.logger.info(
                            "[力控控制器 - 检测点1力反馈] Fx=%.3f, Fy=%.3f, Fz=%.3f, Mx=%.3f, My=%.3f, Mz=%.3f",
                            cue_force[0],
                            cue_force[1],
                            cue_force[2],
                            cue_force[3],
                            cue_force[4],
                            cue_force[5],
                        )
                        if cue_force[0] <= 3:
                            self.logger.warning("[力控控制器] 检测点1失败：小球已掉落")
                            self.grasp_balllost_occurred = True

                            # 尝试安全关闭力控模式
                            try:

                                # 先设置力为0
                                _sdk_set_force_mode_param(
                                    self.robot_master.robot,
                                    frame=1,
                                    selector=[
                                        False,
                                        False,
                                        False,
                                        False,
                                        False,
                                        False,
                                    ],
                                    wrench=[
                                        0.0,
                                        0.0,
                                        0.0,
                                        0.0,
                                        0.0,
                                        0.0,
                                    ],  # 所有力设为0
                                    limit=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                                    source=1,
                                    time=0,
                                    method=1,
                                    distance=0.0,
                                )

                                _sdk_set_force_mode(self.robot_master.robot, False)

                            except Exception as e:
                                self.logger.warning(
                                    "[力控控制器] 关闭力控模式失败: %s", e
                                )

                            return {
                                "stage_changed": False,
                                "completed": False,
                                "error": "MoveL1前检测：小球丢失, 系统将回退到搜索状态",
                                "current_stage": self.current_stage.value,
                            }

                    else:
                        self.logger.debug("[力控控制器 - 力反馈] 无力反馈数据")

                except Exception as e:
                    self.logger.error("[力控控制器] 检测点1异常: %s", e, exc_info=True)

                self.logger.info("[协同动作] 开始协同运动 到下料点 2")
                self.robot_master.robot.move_l(self.fixed_release_position_2)
                self.logger.info(
                    "[力控控制器] MoveL指令已发送 | 目标位置=(%.3f, %.3f, %.3f)",
                    self.fixed_release_position_2.x,
                    self.fixed_release_position_2.y,
                    self.fixed_release_position_2.z,
                )

                # # ✅ 检测点2：MoveL2后，判断小球是否掉落，若掉落，则回退
                # try:
                #     cue_force = self.robot_master.get_current_tcpforce()
                #     if cue_force is not None:
                #         self.logger.info(
                #             "[力控控制器 - 检测点2力反馈] Fx=%.3f, Fy=%.3f, Fz=%.3f, Mx=%.3f, My=%.3f, Mz=%.3f",
                #             cue_force[0],
                #             cue_force[1],
                #             cue_force[2],
                #             cue_force[3],
                #             cue_force[4],
                #             cue_force[5],
                #         )
                #         if cue_force[0] <= 1:
                #             self.logger.warning("[力控控制器] 检测点2失败：小球已掉落")
                #             self.grasp_balllost_occurred = True

                #             # 尝试安全关闭力控模式
                #             try:

                #                 # 先设置力为0
                #                 self.robot_master.robot.SetForceModeParam(
                #                     frame=1,
                #                     selector=[0, 0, 0, 0, 0, 0],
                #                     wrench=[
                #                         0.0,
                #                         0.0,
                #                         0.0,
                #                         0.0,
                #                         0.0,
                #                         0.0,
                #                     ],  # 所有力设为0
                #                     limit=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                #                     source=1,
                #                     time=0,
                #                     method=1,
                #                 )

                #                 self.robot_master.robot.SetForceMode(False)

                #             except Exception as e:
                #                 self.logger.warning(
                #                     "[力控控制器] 关闭力控模式失败: %s", e
                #                 )

                #             return {
                #                 "stage_changed": False,
                #                 "completed": False,
                #                 "error": "MoveL1前检测：小球丢失, 系统将回退到搜索状态",
                #                 "current_stage": self.current_stage.value,
                #             }

                #     else:
                #         self.logger.debug("[力控控制器 - 力反馈] 无力反馈数据")

                # except Exception as e:
                #     self.logger.error("[力控控制器] 检测点1异常: %s", e, exc_info=True)

                # 5. Master退出EMG模式(带超时检测)
                emg_exit_timeout = 3.0  # EMG退出超时时间(秒)
                emg_exit_start_time = time.time()

                try:
                    _sdk_emg_cmd(self.robot_master.robot, 3)
                    await trio.sleep(0.1)

                    # 检查第一步超时
                    if time.time() - emg_exit_start_time > emg_exit_timeout:
                        raise TimeoutError(f"EMG指令(3) 退出超时: 已耗时 {time.time() - emg_exit_start_time:.2f}秒")

                    _sdk_emg_cmd(self.robot_master.robot, 4)
                    await trio.sleep(0.1)

                    # 检查第二步超时
                    if time.time() - emg_exit_start_time > emg_exit_timeout:
                        raise TimeoutError(f"EMG指令(4) 退出超时: 已耗时 {time.time() - emg_exit_start_time:.2f}秒")

                    self.logger.info("[力控控制器] Master EMG模式已关闭 | 耗时=%.2fs", time.time() - emg_exit_start_time)

                except TimeoutError as te:
                    self.logger.error("[力控控制器] Master EMG退出超时: %s", te)
                    raise  # 重新抛出，让外层处理
                except Exception as e:
                    self.logger.error("[力控控制器] Master EMG退出失败: %s", e)
                    raise

                self._transporting_started = True
                self.transport_complete = True
                self.logger.info("[力控控制器] EMG协同运输流程启动完成")

            except TimeoutError as te:
                # EMG超时是严重错误，需要终止程序
                self.logger.error("[力控控制器] EMG操作超时: %s", te)
                raise  # 重新抛出，让外层处理
            except Exception as e:
                self.logger.error("[力控控制器] EMG运输启动失败: %s", e, exc_info=True)
                return {
                    "stage_changed": False,
                    "completed": False,
                    "error": f"EMG运输启动失败: {str(e)}",
                    "current_stage": self.current_stage.value,
                }

        # 等待运输完成(带超时保护)
        # transport_timeout = 120.0  # 120秒超时
        # if elapsed >= transport_timeout:
        #     self.logger.warning(
        #         "[力控控制器] 运输超时 | 已耗时=%.2fs | 超时阈值=%.2fs | 强制进入下一阶段",
        #         elapsed,
        #         transport_timeout,
        #     )
        #     self.transport_complete = True
        #     self._switch_to_stage(ForceControlStage.RELEASING)
        #     return {
        #         "stage_changed": True,
        #         "completed": False,
        #         "error": "运输超时,强制进入释放阶段",
        #         "current_stage": self.current_stage.value,
        #     }

        # TODO: 在实际实现中,这里应该检查MoveL是否完成
        # 目前简化为等待一定时间后自动切换
        transport_wait_time = 10.0  # 运输等待时间
        if elapsed >= transport_wait_time or self.transport_complete:
            self._switch_to_stage(ForceControlStage.RELEASING)
            return {
                "stage_changed": True,
                "completed": False,
                "error": None,
                "current_stage": self.current_stage.value,
            }

        return {
            "stage_changed": False,
            "completed": False,
            "error": None,
            "current_stage": self.current_stage.value,
        }

    async def _handle_releasing_stage(self, elapsed: float) -> Dict[str, Any]:
        """
        处理RELEASING阶段 - 释放小球

        带超时保护: 若2秒内未检测到力释放,强制结束
        """
        self.logger.info(
            "[力控控制器] RELEASING阶段 | 已耗时=%.2fs | 超时=%.2fs",
            elapsed,
            self.release_timeout,
        )

        # 第一次进入RELEASING阶段时,执行释放力控设置
        if not hasattr(self, "_releasing_force_configured"):
            self._releasing_force_configured = False

        if not self._releasing_force_configured:
            try:
                self.logger.info("[力控控制器] 开始配置释放力控参数")

                # Master 设置力位混合参数 (反向力释放)
                _sdk_set_force_mode_param(
                    self.robot_master.robot,
                    frame=1,
                    selector=[False, False, False, False, False, False],
                    wrench=[-30.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向-30N (反向力)
                    limit=[30.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向20mm/s
                    source=1,
                    time=0,
                    method=1,
                    distance=0.0,
                )
                self.logger.info(
                    "[力控控制器] 释放力控参数已设置 | 坐标系=%d | 力目标=%s | 速度限制=%s",
                    1,
                    [-30.0, 0.0, 0.0],
                    [20.0, 0.0, 0.0],
                )

                self._releasing_force_configured = True

            except Exception as e:
                self.logger.error("[力控控制器] 释放力控配置失败: %s", e, exc_info=True)
                return {
                    "stage_changed": False,
                    "completed": False,
                    "error": f"释放力控配置失败: {str(e)}",
                    "current_stage": self.current_stage.value,
                }

        # 超时检查
        # if elapsed >= self.release_timeout:
        #     self.logger.warning(
        #         "[力控控制器] 释放超时 | 已耗时=%.2fs | 超时阈值=%.2fs | 强制完成",
        #         elapsed,
        #         self.release_timeout,
        #     )

        #     # 关闭力控模式
        #     try:
        #         self.robot_master.robot.SetForceMode(False)
        #         self.logger.info("[力控控制器] 释放力控模式已关闭")
        #     except Exception as e:
        #         self.logger.warning("[力控控制器] 关闭力控模式失败: %s", e)

        #     self._switch_to_stage(ForceControlStage.COMPLETED)
        #     return {
        #         "stage_changed": True,
        #         "completed": True,
        #         "error": "释放超时,强制完成",
        #         "current_stage": self.current_stage.value,
        #     }

        is_releasing = False

        try:
            cue_force = self.robot_master.get_current_tcpforce()
            if cue_force is not None:
                self.logger.info(
                    "[力控控制器 - 力反馈] Fx=%.3f, Fy=%.3f, Fz=%.3f, Mx=%.3f, My=%.3f, Mz=%.3f",
                    cue_force[0],
                    cue_force[1],
                    cue_force[2],
                    cue_force[3],
                    cue_force[4],
                    cue_force[5],
                )
                if cue_force[0] < 1:
                    is_releasing = True
            else:
                self.logger.debug("[力控控制器 - 力反馈] 无力反馈数据")

        except Exception as e:
            self.logger.error("[力控控制器] 获取力反馈失败: %s", e, exc_info=True)

        # TODO: 在实际实现中,这里应该检查力传感器反馈确认释放
        # 目前简化为等待一定时间后自动切换
        release_wait_time = 1.0
        if elapsed >= release_wait_time or is_releasing:
            self.release_success = True

            # 关闭力控模式
            try:

                # Master 设置力位混合参数
                _sdk_set_force_mode_param(
                    self.robot_master.robot,
                    frame=1,
                    selector=[False, False, False, False, False, False],
                    wrench=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向5N
                    limit=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],  # X方向20mm/s
                    source=1,
                    time=0,
                    method=1,
                    distance=0.0,
                )

                self.logger.info(
                    "[力控控制器] 力控参数已设置 | 坐标系=%d | 力目标=%s | 速度限制=%s",
                    1,
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                )

                _sdk_set_force_mode(self.robot_master.robot, False)
                self.logger.info("[力控控制器] 释放力控模式已关闭")
            except Exception as e:
                self.logger.warning("[力控控制器] 关闭力控模式失败: %s", e)

            self._switch_to_stage(ForceControlStage.COMPLETED)
            return {
                "stage_changed": True,
                "completed": True,
                "error": None,
                "current_stage": self.current_stage.value,
            }

        return {
            "stage_changed": False,
            "completed": False,
            "error": None,
            "current_stage": self.current_stage.value,
        }

    def _switch_to_stage(self, new_stage: ForceControlStage):
        """切换到指定阶段"""
        old_stage = self.current_stage
        self.current_stage = new_stage
        self.stage_entry_time = time.time()

        self.logger.info(
            "[力控控制器] 阶段切换: %s -> %s",
            old_stage.value,
            new_stage.value,
        )

    def get_current_stage_info(self) -> Dict[str, Any]:
        """获取当前阶段信息"""
        elapsed = time.time() - self.stage_entry_time if self.stage_entry_time else 0.0

        return {
            "stage": self.current_stage.value,
            "elapsed_time": elapsed,
            "grasp_success": self.grasp_success,
            "transport_complete": self.transport_complete,
            "release_success": self.release_success,
            "is_initialized": self.is_initialized,
        }


# ====================== 主控制器类 ======================


class DualArmVisualServoSystem:
    """双机械臂视觉伺服系统主控制器"""

    def __init__(self, config: SystemConfig):
        self.config = config
        self.logger = setup_enhanced_logging()
        self.error_handler = ErrorHandler()

        # 初始化状态机
        self.state_machine = StateMachine(SystemState.INITIALIZING)
        self._setup_state_transitions()

        # 系统组件
        self.robot_master = None
        self.robot_slave = None
        self.camera = None
        self.dual_arm_coordinator = None
        self.udp_broadcaster = None

        # 控制器 - 使用多阶段控制器
        self.spiral_controller = SpiralSearchController(config)
        self.servo_controller = MultiStageVisualServoController(config)

        # 安全区域检查器 - 从SystemConfig读取配置
        self.safe_zone_checker = create_safe_zone_checker_from_system_config(config)

        # 干涉区检测器列表 - 支持多个干涉区
        self.interference_zone_checkers = []

        # 干涉区1: 区域外触发干涉 (原有干涉区)
        interference_config_1 = InterferenceZoneConfig(
            point1=np.array([150.0, -100.0, 150.0]),  # 对角点1 (毫米)
            point2=np.array([850.0, -668.0, 500.0]),  # 对角点2 (毫米)
            rule_type=InterferenceRuleType.OUTSIDE,  # 区域外触发干涉
            enabled=True,
            check_master=True,
            check_slave=True,
            interference_confirm_frames=3,
            enable_logging=True,
            base_transform=config.dual_arm_base_transform,
        )
        # self.interference_zone_checkers.append(
        #     InterferenceZoneChecker(interference_config_1)
        # )

        # 干涉区2: 区域内触发干涉 (新增干涉区)
        interference_config_2 = InterferenceZoneConfig(
            point1=np.array([340.0, -260.0, 200.0]),  # 对角点1 (毫米)
            point2=np.array([620.0, -195.0, 300.0]),  # 对角点2 (毫米)

            rule_type=InterferenceRuleType.INSIDE,  # 区域内触发干涉
            enabled=True,
            check_master=True,
            check_slave=True,
            interference_confirm_frames=3,
            enable_logging=True,
            base_transform=config.dual_arm_base_transform,
        )
        self.interference_zone_checkers.append(
            InterferenceZoneChecker(interference_config_2)
        )

        # 力位控制器 - 延迟初始化
        self.force_controller = None

        # 力位控制固定放置位置
        self.fixed_release_position_1 = Location(
            450.000, -170.0, 300.0, 56.128, 178.667, -124.502, 25
        )

        self.fixed_release_position_2 = Location(
            450.000, -170.0, 250.0, 56.128, 178.667, -124.502, 25
        )

        # 状态变量
        self.fps_counter = FPSCounter(window_size=60)
        self.current_control_mode = ControlMode.VELOCITY
        self.consecutive_ball_detections = 0
        self.search_start_time = None
        self.ball_position_for_udp = None
        self.previous_state_before_emergency = None

        # 安全状态显示
        self.last_safe_status = None
        self.visualizer = SafeZoneVisualizer()

        # 显示参数
        self.current_detection_mode = config.detection_mode
        self.scale_factor = config.scale_factor

    def _setup_state_transitions(self):
        """设置状态转换规则"""

        # 初始化完成 -> 空闲
        self.state_machine.add_transition(
            StateTransition(
                SystemState.INITIALIZING,
                SystemState.IDLE,
                condition=lambda ctx: ctx.get("initialization_complete", False),
                action=lambda: self.logger.info("[状态机] 系统初始化完成,进入空闲状态"),
            )
        )

        # 空闲 -> 搜索 (无球检测时)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.IDLE,
                SystemState.SEARCHING,
                condition=lambda ctx: ctx.get("ball_count", 0) == 0,
                action=self._start_searching,
            )
        )

        # 搜索 -> 视觉伺服 (检测到球)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.SEARCHING,
                SystemState.VISUAL_SERVO,
                condition=lambda ctx: ctx.get("consecutive_detections", 0)
                >= self.config.ball_detection_threshold,
                action=self._start_visual_servo,
            )
        )

        # 空闲 -> 视觉伺服 (检测到球)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.IDLE,
                SystemState.VISUAL_SERVO,
                condition=lambda ctx: ctx.get("consecutive_detections", 0)
                >= self.config.ball_detection_threshold,
                action=self._start_visual_servo,
            )
        )

        # 视觉伺服 -> 搜索 (丢失目标)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.VISUAL_SERVO,
                SystemState.SEARCHING,
                # 使用伺服控制器的容忍逻辑,只有当控制器确认丢失时才切换
                # 注意: GRASPED阶段没有 stage_configs,需要排除
                condition=lambda ctx: (
                    self.servo_controller.current_stage != VisualServoStage.CONVERGED
                    and self.servo_controller.current_stage
                    in self.servo_controller.stage_configs
                    and self.servo_controller.target_lost_frames
                    > self.servo_controller.stage_configs[
                        self.servo_controller.current_stage
                    ].max_lost_frames
                ),
                action=self._restart_searching,
            )
        )

        # 搜索超时 -> 等待
        self.state_machine.add_transition(
            StateTransition(
                SystemState.SEARCHING,
                SystemState.WAITING,
                condition=lambda ctx: (
                    ctx.get("search_start_time")
                    and time.time() - ctx.get("search_start_time", 0)
                    > self.config.max_search_time
                ),
                action=lambda: self.logger.warning(
                    "[状态机] 搜索超时,进入等待状态 | 超时时长=%.1fs",
                    self.config.max_search_time,
                ),
            )
        )

        # 等待 -> 视觉伺服 (检测到球)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.WAITING,
                SystemState.VISUAL_SERVO,
                condition=lambda ctx: ctx.get("ball_count", 0) > 0,
                action=lambda: self.logger.info(
                    "[状态机] 等待状态下检测到目标,切换到视觉伺服"
                ),
            )
        )

        # 视觉伺服 -> 力位控制 (视觉伺服收敛完成)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.VISUAL_SERVO,
                SystemState.FORCE_POSITION_CONTROL,
                condition=lambda ctx: self.servo_controller.current_stage
                == VisualServoStage.CONVERGED,
                action=self._start_force_control,
            )
        )

        # 力位控制 → 搜索 (夹持超时，回退恢复)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.FORCE_POSITION_CONTROL,
                SystemState.SEARCHING,
                condition=lambda ctx: (
                    hasattr(self, "force_control_controller")
                    and self.force_control_controller.grasp_timeout_occurred
                ),
                action=self._handle_grasp_timeout_recovery,
            )
        )

        # 力位控制 → 搜索 (EMG协同小球掉落，回退恢复)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.FORCE_POSITION_CONTROL,
                SystemState.SEARCHING,
                condition=lambda ctx: (
                    hasattr(self, "force_control_controller")
                    and self.force_control_controller.grasp_balllost_occurred
                ),
                action=self._handle_grasp_balllost_recovery,
            )
        )

        # 力位控制 -> 重置 (力控完成)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.FORCE_POSITION_CONTROL,
                SystemState.RESETTING,
                condition=lambda ctx: ctx.get("force_control_completed", False),
                action=lambda: self.logger.info("[状态机] 力位控制完成,开始系统重置"),
            )
        )

        # 重置 -> 空闲 (重置完成)
        self.state_machine.add_transition(
            StateTransition(
                SystemState.RESETTING,
                SystemState.IDLE,
                condition=lambda ctx: ctx.get("reset_completed", False),
                action=lambda: self.logger.info(
                    "[状态机] 系统重置完成,返回空闲状态,准备下一轮循环"
                ),
            )
        )

    def _start_searching(self):
        """开始搜索动作 - 首次搜索"""
        if self.robot_master:
            current_pose = self.robot_master.get_current_pose()
            if current_pose:
                # 首次搜索,使用INITIAL_SEARCH模式
                self.spiral_controller.start_search(
                    self.config.initial_search_center,
                    current_pose,
                    search_mode=SearchMode.INITIAL_SEARCH,
                )
                self.search_start_time = time.time()
                self.consecutive_ball_detections = 0

                # 更新双臂协调器参数为搜索配置
                self._update_dual_arm_for_search(INITIAL_SEARCH_CONFIG)

                self.logger.info("[状态机] 启动首次螺旋搜索模式")

                # 清除UDP广播数据
                self.ball_position_for_udp = None

    def _start_visual_servo(self):
        """开始视觉伺服动作"""
        self.spiral_controller.stop_search()
        self.servo_controller.reset()
        # 默认进入 APPROACH 阶段
        self.servo_controller._switch_to_stage(VisualServoStage.APPROACH)
        self._update_dual_arm_coordinator_params()
        self.logger.info("[状态机] 切换到视觉伺服模式")

    def _restart_searching(self):
        """重新开始搜索动作 - 视觉伺服丢失后"""
        if self.robot_master:
            current_pose = self.robot_master.get_current_pose()
            if current_pose:
                # 视觉伺服丢失后重新搜索,使用RE_SEARCH_LOST模式
                # 这样可以确保从圆盘边缘开始搜索,避免搜索范围太小
                self.spiral_controller.start_search(
                    self.config.initial_search_center,
                    current_pose,
                    search_mode=SearchMode.RE_SEARCH_LOST,
                )
                self.search_start_time = time.time()

                # 重新搜索时,重置双臂间距到搜索配置
                # 避免因视觉伺服过程中双臂靠近而导致重新找到小球后挤压
                self._update_dual_arm_for_search(RE_SEARCH_CONFIG)

                self.logger.warning(
                    "[状态机] 目标丢失,重新开始搜索 | 双臂间距已重置=%.1fmm",
                    RE_SEARCH_CONFIG.dual_arm_offset[0],
                )

                # 清除UDP广播数据
                self.ball_position_for_udp = None

    def _handle_grasp_timeout_recovery(self):
        """处理夹持超时后的恢复动作"""
        self.logger.warning("[状态机] 检测到夹持超时，回退到搜索状态进行恢复")

        # 1. 重置力控控制器
        if hasattr(self, "force_control_controller"):
            self.force_control_controller.reset()
            self.logger.info("[状态机] 力控控制器已重置")

        # 1.5 重置视觉伺服控制器
        self.servo_controller.reset()
        self.logger.info("[状态机] 视觉伺服控制器已重置")

        # 2. 确保EMI模式已启用
        try:
            if self.robot_master and not self.robot_master.emi_mode_enabled:
                self.robot_master.enable_emi_mode()
                self.logger.info("[状态机] Master EMI模式已重新启用")

            if self.robot_slave and not self.robot_slave.emi_mode_enabled:
                # 1.1 Slave 获取权限
                self.logger.info("[重置状态] Slave尝试获取控制权限...")

                self.robot_slave.ctrl.login()
                self.logger.info("[重置状态] Login...")

                self.robot_slave.robot = self.robot_slave.ctrl.add_robot(1)
                self.logger.info("[重置状态] AddRobot...")
                self.logger.info("[重置状态] Slave SDK权限已获取")

                self.robot_slave.enable_emi_mode()
                self.logger.info("[状态机] Slave EMI模式已重新启用")

        except Exception as e:
            self.logger.error("[状态机] 重新启用EMI模式失败: %s", e)

        # 3. 重新启动搜索
        if self.robot_master:
            current_pose = self.robot_master.get_current_pose()
            if current_pose:
                # 使用RE_SEARCH_LOST模式重新搜索
                self.spiral_controller.start_search(
                    self.config.initial_search_center,
                    current_pose,
                    search_mode=SearchMode.RE_SEARCH_LOST,
                )
                self.search_start_time = time.time()

                self.consecutive_ball_detections = 0

                # 重置双臂间距到搜索配置
                self._update_dual_arm_for_search(RE_SEARCH_CONFIG)

                self.logger.warning(
                    "[状态机] 夹持超时恢复 | 已重启搜索 | 双臂间距=%.1fmm",
                    RE_SEARCH_CONFIG.dual_arm_offset[0],
                )

        # 4. 清除UDP广播数据
        self.ball_position_for_udp = None

    def _handle_grasp_balllost_recovery(self):
        """处理夹持小球丢失后的恢复动作"""
        self.logger.warning("[状态机] 检测到夹持超时，回退到搜索状态进行恢复")

        # 1. 重置力控控制器
        if hasattr(self, "force_control_controller"):
            self.force_control_controller.reset()
            self.logger.info("[状态机] 力控控制器已重置")

        # 1.5 重置视觉伺服控制器
        self.servo_controller.reset()
        self.logger.info("[状态机] 视觉伺服控制器已重置")

        # 2. Master退出EMG模式
        _sdk_emg_cmd(self.robot_master.robot, 3)
        time.sleep(0.01)

        _sdk_emg_cmd(self.robot_master.robot, 4)
        time.sleep(0.01)
        self.logger.info("[力控控制器] Master EMG模式已关闭")

        # 3. 确保EMI模式已启用
        try:
            if self.robot_master and not self.robot_master.emi_mode_enabled:
                self.robot_master.enable_emi_mode()
                self.logger.info("[状态机] Master EMI模式已重新启用")

            if self.robot_slave and not self.robot_slave.emi_mode_enabled:
                # 1.1 Slave 获取权限
                self.logger.info("[重置状态] Slave尝试获取控制权限...")

                self.robot_slave.ctrl.login()
                self.logger.info("[重置状态] Login...")

                self.robot_slave.robot = self.robot_slave.ctrl.add_robot(1)
                self.logger.info("[重置状态] AddRobot...")
                self.logger.info("[重置状态] Slave SDK权限已获取")

                self.robot_slave.enable_emi_mode()
                self.logger.info("[状态机] Slave EMI模式已重新启用")

        except Exception as e:
            self.logger.error("[状态机] 重新启用EMI模式失败: %s", e)

        # 4. 重新启动搜索
        if self.robot_master:
            current_pose = self.robot_master.get_current_pose()
            if current_pose:
                # 使用RE_SEARCH_LOST模式重新搜索
                self.spiral_controller.start_search(
                    self.config.initial_search_center,
                    current_pose,
                    search_mode=SearchMode.RE_SEARCH_LOST,
                )
                self.search_start_time = time.time()

                self.consecutive_ball_detections = 0

                # 重置双臂间距到搜索配置
                self._update_dual_arm_for_search(RE_SEARCH_CONFIG)

                self.logger.warning(
                    "[状态机] 夹持超时恢复 | 已重启搜索 | 双臂间距=%.1fmm",
                    RE_SEARCH_CONFIG.dual_arm_offset[0],
                )

        # 4. 清除UDP广播数据
        self.ball_position_for_udp = None

    def _start_force_control(self):
        """开始力位控制动作"""
        # 初始化力控控制器 (如果还未初始化)
        if not hasattr(self, "force_control_controller"):
            self.force_control_controller = ForceControlController(self.config)
            self.force_control_controller.set_robots(
                self.robot_master, self.robot_slave, self.force_controller
            )

        # 启动力控流程
        self.force_control_controller.start()

        self.logger.info(
            "[状态机] 视觉伺服收敛完成,切换到力位控制模式 | 初始阶段=PREPARING"
        )

        # 标记:EMI退出逻辑将在ForceControlController的PREPARING阶段执行
        # 参见_handle_preparing_stage()方法

    def _update_dual_arm_for_search(self, search_config: SearchStageConfig):
        """更新双臂协调器参数为搜索配置"""
        if self.dual_arm_coordinator:
            self.dual_arm_coordinator.target_offset = search_config.dual_arm_offset
            self.dual_arm_coordinator.kp_position = search_config.dual_arm_kp
            self.dual_arm_coordinator.ki_position = search_config.dual_arm_ki
            self.dual_arm_coordinator.kd_position = search_config.dual_arm_kd
            self.dual_arm_coordinator.max_velocity = search_config.dual_arm_max_velocity

            self.logger.info(
                "[双臂协调] 搜索参数已更新 | 阶段=%s | 间距=%.1fmm | Kp=%.2f | Ki=%.3f | Kd=%.2f",
                search_config.stage_name,
                search_config.dual_arm_offset[0],
                search_config.dual_arm_kp,
                search_config.dual_arm_ki,
                search_config.dual_arm_kd,
            )

    def _get_tool_position(
        self, flange_position: np.ndarray, tool_offset: np.ndarray
    ) -> np.ndarray:
        """
        将法兰中心位置转换为工具末端位置

        Args:
            flange_position: 法兰中心位置 [x, y, z] (米)
            tool_offset: 工具偏置 [dx, dy, dz] (毫米)

        Returns:
            工具末端位置 [x, y, z] (米)
        """
        # 将偏置从毫米转换为米
        offset_m = tool_offset / 1000.0
        return flange_position + offset_m

    async def initialize_system(self) -> bool:
        """初始化系统"""
        try:
            self.logger.info(
                "[系统] ========== 开始初始化双机械臂视觉伺服系统 =========="
            )

            # 初始化机械臂
            self.robot_master = Master_RobotController(self.config.master_ip)
            master_success = self.robot_master.connect()
            self.logger.info(
                "[机械臂] Master连接状态: %s | IP=%s",
                "成功" if master_success else "失败",
                self.config.master_ip,
            )

            self.robot_slave = Slave_RobotController(self.config.slave_ip)
            slave_success = self.robot_slave.connect()
            self.logger.info(
                "[机械臂] Slave连接状态: %s | IP=%s",
                "成功" if slave_success else "失败",
                self.config.slave_ip,
            )

            if not (master_success and slave_success):
                raise RobotControlException("机械臂连接失败")

            # if not (master_success):
            #     raise RobotControlException("机械臂连接失败")

            # 启用EMI模式
            self.logger.info("[机械臂] 正在启用EMI模式...")
            master_emi = self.robot_master.enable_emi_mode()
            slave_emi = self.robot_slave.enable_emi_mode()

            if not (master_emi and slave_emi):
                raise RobotControlException("EMI模式启用失败")

            # if not (master_emi):
            #     raise RobotControlException("EMI模式启用失败")

            # 初始化相机
            self.camera = Camera()
            camera_success = self.camera.open()
            self.logger.info(
                "[视觉] 相机初始化状态: %s", "成功" if camera_success else "失败"
            )

            if not camera_success:
                raise VisionException("相机初始化失败")

            # 初始化UDP广播器
            self.udp_broadcaster = UDPBallBroadcaster(
                port=self.config.udp_port, ip=self.config.udp_ip
            )
            udp_success = self.udp_broadcaster.initialize()
            self.logger.info(
                "[通信] UDP广播器初始化: %s | 端口=%d | IP=%s",
                "成功" if udp_success else "失败",
                self.config.udp_port,
                self.config.udp_ip,
            )

            # 初始化双臂协调器(使用初始配置)
            initial_config = INITIAL_SEARCH_CONFIG
            self.dual_arm_coordinator = DualArmCoordinator(
                target_offset=initial_config.dual_arm_offset,
                base_transform=self.config.dual_arm_base_transform,
                kp_position=initial_config.dual_arm_kp,
                ki_position=initial_config.dual_arm_ki,
                kd_position=initial_config.dual_arm_kd,
                max_velocity=initial_config.dual_arm_max_velocity,
                max_acceleration=self.config.dual_arm_max_acceleration,
                deadzone=self.config.dual_arm_deadzone,
                dt=self.config.control_dt,
            )

            self.logger.info("[系统] ========== 系统初始化完成 ==========")
            return True

        except Exception as e:
            self.logger.error("[系统] 系统初始化失败: %s", e, exc_info=True)
            return False

    async def run_main_loop(self):
        """主控制循环"""
        self.logger.info("[系统] ========== 启动主控制循环 ==========")

        # 初始化系统
        if not await self.initialize_system():
            self.logger.critical("[系统] 系统初始化失败,无法启动主控制循环")
            return

        try:
            while True:

                try:
                    # 获取图像帧
                    frames = self.camera.read_frame()
                    if frames is None:
                        self.logger.warning("[视觉] 无法获取图像帧")
                        continue

                    # 检测小球
                    ball_result = detect_balls(
                        frames["color"],
                        mode=self.current_detection_mode,
                        scale_factor=self.scale_factor,
                        draw_result=True,
                        min_area=self.config.min_area,
                        min_circularity=self.config.min_circularity,
                        min_radius=self.config.min_radius,
                        max_radius=self.config.max_radius,
                        hsv_lower=self.config.hsv_lower,
                        hsv_upper=self.config.hsv_upper,
                    )

                    # 更新连续检测计数
                    if ball_result["count"] > 0:
                        self.consecutive_ball_detections += 1
                    else:
                        self.consecutive_ball_detections = 0

                    # ========== 始终执行:计算小球位置用于UDP广播 ==========
                    # 根据设计文档,小球检测结果应该在所有状态下都可用
                    if ball_result["count"] > 0:
                        try:
                            # 获取球的像素坐标
                            x, y, pixel_radius = ball_result["centers"][0]

                            # 估计距离
                            focal_length = self.config.get_focal_length()
                            distance = self._estimate_ball_distance(
                                pixel_radius, focal_length
                            )

                            if distance is not None:
                                # 转换到相机坐标系
                                cam_x, cam_y, cam_z = pixel_to_camera_coords_improved(
                                    x,
                                    y,
                                    distance,
                                    self.config.camera_matrix,
                                    self.config.dist_coeffs,
                                )

                                # 更新UDP广播位置(小球在相机坐标系下的位置,单位:mm)
                                self.ball_position_for_udp = np.array(
                                    [cam_x, cam_y, cam_z]
                                )
                            else:
                                self.ball_position_for_udp = None
                        except Exception as e:
                            self.logger.debug("[视觉检测] 小球位置计算失败: %s", e)
                            self.ball_position_for_udp = None
                    else:
                        # 无球时清空位置
                        self.ball_position_for_udp = None

                    # 获取当前机械臂状态
                    current_master_pose = self.robot_master.get_current_pose()
                    current_master_position = np.array(current_master_pose[:3]) / 1000.0

                    # 获取slave机械臂状态
                    current_slave_pose = self.robot_slave.get_current_pose()
                    current_slave_position = np.array(current_slave_pose[:3]) / 1000.0

                    # ========== 干涉区检测 (多区域) ==========
                    interference_confirmed = False
                    for idx, checker in enumerate(self.interference_zone_checkers):
                        interference_result = checker.check_interference(
                            master_position=current_master_position,
                            slave_position=current_slave_position,
                        )

                        # 如果任一干涉区确认干涉,立即设置标志并停止检测
                        if interference_result.get("is_confirmed", False):
                            interference_confirmed = True
                            self.logger.debug("[干涉检测] 干涉区%d确认干涉", idx + 1)
                            break  # 任一区域触发即停止

                    # 检查力控是否完成
                    force_control_completed = False
                    if (
                        hasattr(self, "force_control_controller")
                        and self.force_control_controller.is_initialized
                    ):
                        stage_info = (
                            self.force_control_controller.get_current_stage_info()
                        )
                        force_control_completed = (
                            stage_info["stage"] == ForceControlStage.COMPLETED.value
                        )

                    # 检查重置是否完成
                    # 由 _handle_resetting_state 设置 self.reset_motion_completed
                    reset_completed = getattr(self, "reset_motion_completed", False)

                    # 准备状态机上下文
                    state_context = {
                        "ball_count": ball_result["count"],
                        "consecutive_detections": self.consecutive_ball_detections,
                        "search_start_time": self.search_start_time,
                        "initialization_complete": True,
                        "current_position": current_master_position,
                        "force_control_completed": force_control_completed,
                        "reset_completed": reset_completed,
                    }

                    # 更新状态机
                    self.state_machine.update(state_context)

                    # 根据当前状态执行相应控制
                    velocity_command = await self._execute_state_control(
                        ball_result,
                        current_master_pose,
                        current_master_position,
                        current_slave_pose,
                        current_slave_position,
                    )

                    # ========== 干涉区检测覆盖 ==========
                    # 如果检测到干涉,强制覆盖速度命令为零
                    if interference_confirmed:
                        self.logger.warning(
                            "[控制-干涉区] 已确认干涉! 发送零速度命令 | Master干涉=%s | Slave干涉=%s",
                            interference_result.get("master_interfering", False),
                            interference_result.get("slave_interfering", False),
                        )
                        # 发送零速度命令以主动停止机械臂
                        velocity_command = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

                    # 发送控制指令前检查上电状态和运动状态
                    if velocity_command is not None:
                        # 获取两个机械臂的上电状态
                        master_power_state = self.robot_master.get_power_state()
                        slave_power_state = self.robot_slave.get_power_state()

                        # 获取两个机械臂的运动状态
                        master_motion_state = self.robot_master.get_motion_state()
                        slave_motion_state = self.robot_slave.get_motion_state()

                        # 状态名称映射
                        power_state_names = {
                            0: "已下电",
                            1: "已上电",
                            2: "上电中",
                            3: "下电中",
                        }

                        motion_state_names = {
                            0: "运动停止",
                            1: "准备运动",
                            2: "运动中",
                        }

                        # ========== 检查1: 上电状态 ==========
                        # 只有当两个机械臂都处于"已上电"状态（值为1）时才继续检查
                        if master_power_state is None or slave_power_state is None:
                            self.logger.error(
                                "[控制] 无法获取机械臂上电状态，系统即将停止 | Master=%s | Slave=%s",
                                master_power_state,
                                slave_power_state,
                            )
                            break
                        elif master_power_state != 1 or slave_power_state != 1:
                            self.logger.error(
                                "[控制] 机械臂未处于上电状态，系统即将停止 | Master=%s | Slave=%s",
                                power_state_names.get(
                                    master_power_state, f"未知({master_power_state})"
                                ),
                                power_state_names.get(
                                    slave_power_state, f"未知({slave_power_state})"
                                ),
                            )
                            break

                        # ========== 检查2: 运动状态 ==========
                        # 只有当两个机械臂都处于"运动中"状态（值为2）时才发送指令
                        # 如果是"运动停止"(0)或"准备运动"(1)则break
                        if master_motion_state is None or slave_motion_state is None:
                            self.logger.error(
                                "[控制] 无法获取机械臂运动状态，系统即将停止 | Master=%s | Slave=%s",
                                master_motion_state,
                                slave_motion_state,
                            )
                            break
                        elif master_motion_state in [
                            0,
                        ] or slave_motion_state in [
                            0,
                        ]:
                            self.logger.error(
                                "[控制] 机械臂未处于运动中状态，系统即将停止 | Master=%s | Slave=%s",
                                motion_state_names.get(
                                    master_motion_state, f"未知({master_motion_state})"
                                ),
                                motion_state_names.get(
                                    slave_motion_state, f"未知({slave_motion_state})"
                                ),
                            )
                            break
                        elif master_motion_state == 2 and slave_motion_state == 2:
                            # 两个机械臂都处于已上电且运动中状态，可以安全发送指令
                            await self._send_control_commands(
                                velocity_command, current_master_pose
                            )

                        elif master_motion_state == 2 and slave_motion_state == 1:
                            # 两个机械臂都处于已上电且运动中状态，可以安全发送指令
                            await self._send_control_commands(
                                velocity_command, current_master_pose
                            )

                        elif master_motion_state == 1 and slave_motion_state == 2:
                            # 两个机械臂都处于已上电且运动中状态，可以安全发送指令
                            await self._send_control_commands(
                                velocity_command, current_master_pose
                            )
                        elif master_motion_state == 1 and slave_motion_state == 1:
                            # 两个机械臂都处于已上电且运动中状态，可以安全发送指令
                            await self._send_control_commands(
                                velocity_command, current_master_pose
                            )
                        else:
                            # 其他未预期的运动状态
                            self.logger.warning(
                                "[控制] 机械臂运动状态异常，跳过本次发送 | Master=%s | Slave=%s",
                                motion_state_names.get(
                                    master_motion_state, f"未知({master_motion_state})"
                                ),
                                motion_state_names.get(
                                    slave_motion_state, f"未知({slave_motion_state})"
                                ),
                            )

                    # UDP广播球位置
                    if self.udp_broadcaster and self.udp_broadcaster.is_initialized:
                        try:
                            # 获取夹持状态
                            is_grasped = (
                                hasattr(self, "force_control_controller")
                                and self.force_control_controller.is_initialized
                                and self.force_control_controller.grasp_success
                                and not self.force_control_controller.release_success
                            )

                            self.udp_broadcaster.send_ball_position(
                                position=self.ball_position_for_udp,
                                ball_id=1,
                                is_grasped=is_grasped,
                                system_state=self.state_machine.current_state.name,
                            )
                        except Exception as udp_error:
                            self.logger.debug("[通信] UDP广播失败: %s", udp_error)

                    # 显示结果
                    self._display_results(ball_result, frames)

                    # 处理键盘输入
                    if self._handle_keyboard_input():
                        break

                    # 处理成功循环
                    self.error_handler.handle_success()

                except KeyboardInterrupt:
                    self.logger.info("[系统] 收到键盘中断,正在退出...")
                    break

                except TimeoutError as te:
                    # EMG超时错误，直接终止程序
                    self.logger.critical("[系统] EMG超时错误，程序终止: %s", te)
                    self.logger.critical("=" * 80)
                    self.logger.critical("⚠️  EMG通信超时！请执行以下操作：")
                    self.logger.critical("   1. 重启机器人控制柜")
                    self.logger.critical("   2. 等待控制柜完全启动")
                    self.logger.critical("   3. 重新运行本程序")
                    self.logger.critical("=" * 80)
                    break

                except Exception as e:
                    if not self.error_handler.handle_error(e, "主循环"):
                        break

        finally:
            await self._cleanup_resources()

    async def _execute_state_control(
        self,
        ball_result: Dict,
        current_master_pose: List[float],
        current_master_position: np.ndarray,
        current_slave_pose: List[float],
        current_slave_position: np.ndarray,
    ) -> Optional[np.ndarray]:
        """根据当前状态执行控制"""
        current_state = self.state_machine.current_state

        if current_state == SystemState.SEARCHING:
            return self._handle_searching_state(current_master_position)

        elif current_state == SystemState.VISUAL_SERVO:
            return await self._handle_visual_servo_state(
                ball_result,
                current_master_pose,
                current_master_position,
                current_slave_pose,
                current_slave_position,
            )

        elif current_state == SystemState.FORCE_POSITION_CONTROL:
            return await self._handle_force_control_state()

        elif current_state == SystemState.RESETTING:
            return await self._handle_resetting_state()

        elif current_state in [
            SystemState.IDLE,
            SystemState.WAITING,
            SystemState.EMERGENCY_STOP,
        ]:
            return np.zeros(12)

        return None

    def _handle_searching_state(
        self, current_position: np.ndarray
    ) -> Optional[np.ndarray]:
        """处理搜索状态"""
        current_velocity = np.zeros(3)

        search_velocity = self.spiral_controller.get_velocity_command(
            current_position, current_velocity
        )

        if search_velocity is not None:
            return np.concatenate([search_velocity, np.zeros(6)])
        else:
            # 一轮搜索完成,自动重启
            self.logger.info("[搜索] 一轮螺旋搜索完成,重新开始")
            self.spiral_controller.start_search(
                self.config.initial_search_center, current_position
            )
            return np.zeros(12)

    async def _handle_force_control_state(self) -> Optional[np.ndarray]:
        """
        处理力位控制状态

        调用ForceControlController的update()方法来处理子状态流转。
        状态机会根据force_control_completed上下文标志自动转换到RESETTING状态。
        """
        try:
            # 调用力控控制器更新
            result = await self.force_control_controller.update()

            # 记录当前阶段信息
            stage_info = self.force_control_controller.get_current_stage_info()

            if result.get("stage_changed", False):
                self.logger.info(
                    "[力控状态] 阶段变化 | 当前阶段=%s | 耗时=%.2fs",
                    stage_info["stage"],
                    stage_info["elapsed_time"],
                )

            # 检查是否完成
            if result.get("completed", False):
                self.logger.info(
                    "[力控状态] 力位控制流程完成 | 夹持成功=%s | 运输完成=%s | 释放成功=%s",
                    stage_info["grasp_success"],
                    stage_info["transport_complete"],
                    stage_info["release_success"],
                )

                # 设置上下文标志,触发状态机转换到RESETTING
                # 注意: 这个标志会在下一次状态机update时被检查
                # 我们需要在主循环的state_context中添加这个标志

                # 返回None  主循环会正确跳过速度指令发送
                return None

            # 检查错误
            if result.get("error"):
                self.logger.warning("[力控状态] 力控阶段错误: %s", result["error"])

            # 返回None  主循环会正确跳过速度指令发送
            return None

        except TimeoutError as te:
            # EMG超时错误需要终止程序，重新抛出
            self.logger.error("[力控状态] EMG超时错误: %s", te)
            raise  # 重新抛出，让外层处理
        except Exception as e:
            self.logger.error("[力控状态] 处理力控状态时发生错误: %s", e, exc_info=True)

            # 返回None  主循环会正确跳过速度指令发送
            return None

    async def _handle_resetting_state(self) -> Optional[np.ndarray]:
        """
        处理系统重置状态

        流程:
        1. Slave重新获取控制权限
        2. 重新启用EMI模式
        3. 移动到重置位置 [450, -400, 300]
        4. 完成后设置 reset_motion_completed 标志
        """
        try:
            # 1. 初始化 (如果尚未初始化)
            if not getattr(self, "_reset_initialized", False):
                self.logger.info("[重置状态] 开始初始化重置流程")

                try:
                    # 1.1 Slave 获取权限
                    self.logger.info("[重置状态] Slave尝试获取控制权限...")

                    self.robot_slave.ctrl.login()
                    self.logger.info("[重置状态] Login...")

                    self.robot_slave.robot = self.robot_slave.ctrl.add_robot(1)
                    self.logger.info("[重置状态] AddRobot...")

                    self.logger.info("[重置状态] Slave SDK权限已获取")

                    # 1.2 启用EMI模式
                    self.logger.info("[重置状态] 正在启用EMI模式...")
                    master_emi = self.robot_master.enable_emi_mode()
                    slave_emi = self.robot_slave.enable_emi_mode()

                    if not (master_emi and slave_emi):
                        raise RobotControlException("EMI模式启用失败")
                    self.logger.info("[重置状态] EMI模式已启用")

                    # 1.3 配置双臂协调器 (间距250mm)
                    reset_offset = np.array([250.0, 0.0, 0.0, 0.0, 0.0, 0.0])
                    self.dual_arm_coordinator.target_offset = reset_offset
                    # 使用较保守的PID参数以保证平稳
                    self.dual_arm_coordinator.kp_position = 3.0
                    self.logger.info("[重置状态] 双臂协调器已配置 | 目标间距=280mm")

                    self._reset_initialized = True
                    self.reset_motion_completed = False
                    self._reset_start_time = time.time()  # 记录开始时间

                except Exception as e:
                    self.logger.error("[重置状态] 初始化失败: %s", e, exc_info=True)
                    self.reset_motion_completed = False  # 明确标记未完成
                    self._reset_initialized = False  # 重置初始化标志,允许下次重试
                    return None

            # 2. 超时检查
            if not hasattr(self, "_reset_start_time"):
                self._reset_start_time = time.time()

            elapsed = time.time() - self._reset_start_time
            if elapsed > 80.0:  # 80秒超时
                self.logger.error(
                    "[重置状态] 重置超时 | 已耗时=%.1fs | 强制完成", elapsed
                )
                self._reset_initialized = False
                self.reset_motion_completed = True  # 强制完成
                return None

            # 3. 执行运动控制

            # 获取当前Master位置
            current_pose = self.robot_master.get_current_pose()
            current_pos = np.array(current_pose[:3])  # mm

            # 目标位置 (mm)
            target_pos = np.array([350.0, -450.0, 300.0])

            # 计算误差
            error = target_pos - current_pos
            distance = np.linalg.norm(error)

            # 阈值判断 (10mm)
            if distance < 20.0:
                self.logger.info(
                    "[重置状态] 已到达重置位置 | 误差=%.2fmm | 耗时=%.1fs",
                    distance,
                    elapsed,
                )

                # 重置标志位
                self._reset_initialized = False
                self.reset_motion_completed = True
                delattr(self, "_reset_start_time")  # 清除计时器

                return None

            # 计算速度 (P控制 + 速度曲线)
            max_speed = 100.0  # mm/s
            min_speed = 10.0  # mm/s
            slow_down_distance = 50.0  # mm，开始减速的距离
            kp = 0.5

            velocity = error * kp
            speed = np.linalg.norm(velocity)

            # 根据距离动态调整最大速度
            if distance > slow_down_distance:
                # 远距离：使用最大速度
                speed_limit = max_speed
            else:
                # 近距离：线性减速
                speed_limit = max(
                    min_speed, max_speed * (distance / slow_down_distance)
                )

            # 速度限幅
            if speed > speed_limit:
                velocity = (velocity / speed) * speed_limit
            elif speed < min_speed and distance > 0.5:
                # 距离足够但速度太小，设置为最小速度
                if speed > 1e-6:
                    velocity = (velocity / speed) * min_speed
                else:
                    velocity = np.zeros(3)
            elif distance <= 0.5:
                # 非常接近目标，停止
                velocity = np.zeros(3)

            # 构造 12D 指令 (前6位为Master速度)
            cmd = np.zeros(12)
            cmd[:3] = velocity

            # 记录日志 (降频)
            if int(time.time() * 10) % 20 == 0:
                self.logger.info(
                    "[重置状态] 正在移动 | 距离=%.1fmm | 速度=%.1fmm/s", distance, speed
                )

            return cmd

        except Exception as e:
            self.logger.error("[重置状态] 处理重置状态时发生错误: %s", e, exc_info=True)
            return None

    async def _handle_visual_servo_state(
        self,
        ball_result: Dict,
        current_pose: List[float],
        current_position: np.ndarray,
        current_slave_pose: List[float],
        current_slave_position: np.ndarray,
    ) -> Optional[np.ndarray]:
        """处理视觉伺服状态(多阶段版本)"""
        if ball_result["count"] == 0:
            # 更新阶段状态(目标丢失)
            self.servo_controller.update_stage(
                camera_position=np.array([0.0, 0.0, 0.0]), ball_detected=False
            )
            return np.zeros(12)

        try:
            # 获取球的像素坐标
            x, y, pixel_radius = ball_result["centers"][0]

            # 估计距离和3D位置
            focal_length = self.config.get_focal_length()

            distance = self._estimate_ball_distance(pixel_radius, focal_length)

            if distance is None:
                logger.info(f"[多阶段伺服] 距离估算失败，返回零速度")
                return np.zeros(12)

            # 转换到相机坐标系
            cam_x, cam_y, cam_z = pixel_to_camera_coords_improved(
                x, y, distance, self.config.camera_matrix, self.config.dist_coeffs
            )

            # 转换到机械臂基坐标系
            (robot_x, robot_y, robot_z), _ = convert_camera_to_base_frame(
                np.array([cam_x, cam_y, cam_z]),
                np.array([0.0, 0.0, 0.0]),
                np.array(current_pose),
                np.array(self.config.hand_eye_params),
            )

            # 更新卡尔曼滤波器
            position = np.array([robot_x, robot_y, robot_z])
            rotation = np.array([0.0, 0.0, 0.0])
            confidence = np.clip(pixel_radius / 50.0, 0.3, 1.0)

            self.servo_controller.update_filter(position, rotation, confidence)

            # 根据配置的检测模式执行安全检查
            if self.config.safe_zone_check_mode == SafeZoneCheckMode.BALL_ONLY:
                # 模式1: 仅检测小球位置
                if self.servo_controller.filtered_position is not None:
                    logger.info(
                        f"[安全检查-小球模式] 检查位置: {self.servo_controller.filtered_position}"
                    )
                    safe_status = self.safe_zone_checker.check_position(
                        self.servo_controller.filtered_position
                    )
                else:
                    safe_status = {"confirmed_unsafe": False, "confirmed_safe": False}

            elif self.config.safe_zone_check_mode == SafeZoneCheckMode.DUAL_ARM_ONLY:
                # 模式2: 仅检测双臂末端位置
                # 将法兰位置转换为工具末端位置
                master_tool_position = self._get_tool_position(
                    current_position, self.config.master_tool_offset
                )
                slave_tool_position = self._get_tool_position(
                    current_slave_position, self.config.slave_tool_offset
                )

                logger.info(
                    "[安全检查-双臂] 法兰位置 | Master: [%.3f, %.3f, %.3f] | Slave: [%.3f, %.3f, %.3f]",
                    current_position[0],
                    current_position[1],
                    current_position[2],
                    current_slave_position[0],
                    current_slave_position[1],
                    current_slave_position[2],
                )
                # logger.info(
                #     "[安全检查-双臂] 工具位置 | Master: [%.3f, %.3f, %.3f] | Slave: [%.3f, %.3f, %.3f]",
                #     master_tool_position[0],
                #     master_tool_position[1],
                #     master_tool_position[2],
                #     slave_tool_position[0],
                #     slave_tool_position[1],
                #     slave_tool_position[2],
                # )

                safe_status = self.safe_zone_checker.check_dual_arm_positions(
                    master_position=master_tool_position,  # 使用工具坐标
                    slave_position=slave_tool_position,  # 使用工具坐标
                    base_transform=self.config.dual_arm_base_transform,
                )

            elif self.config.safe_zone_check_mode == SafeZoneCheckMode.COMPREHENSIVE:
                # 模式3: 综合检测 (小球+双臂)
                # 将法兰位置转换为工具末端位置
                master_tool_position = self._get_tool_position(
                    current_position, self.config.master_tool_offset
                )
                slave_tool_position = self._get_tool_position(
                    current_slave_position, self.config.slave_tool_offset
                )

                logger.info("[安全检查-综合模式] 检测小球+双臂 (使用工具坐标)")
                safe_status = self.safe_zone_checker.check_comprehensive(
                    ball_position=self.servo_controller.filtered_position,
                    master_position=master_tool_position,  # 使用工具坐标
                    slave_position=slave_tool_position,  # 使用工具坐标
                    base_transform=self.config.dual_arm_base_transform,
                )

            else:
                # 默认为安全
                safe_status = {"confirmed_unsafe": False, "confirmed_safe": False}

            # 保存安全状态用于显示 (直接使用已计算的safe_status,避免重复计算)
            self.last_safe_status = safe_status

            # 更新阶段状态 (含安全检查)
            camera_position = np.array([cam_x, cam_y, cam_z])
            stage_changed = self.servo_controller.update_stage_with_safety(
                camera_position=camera_position,
                ball_detected=True,
                safe_status=safe_status,
            )

            # 如果阶段发生变化,更新双臂协调器参数
            if stage_changed:
                self._update_dual_arm_coordinator_params()

            # 计算视觉伺服指令
            camera_rotation = np.array([0.0, 0.0, 0.0])

            servo_command = self.servo_controller.compute_servo_command(
                current_pose, camera_position, camera_rotation
            )

            if servo_command is not None:
                # 检查是否到达CONVERGED阶段
                if self.servo_controller.current_stage == VisualServoStage.CONVERGED:
                    self.logger.info("[视觉伺服] 到达CONVERGED阶段,视觉伺服收敛完成")
                    # CONVERGED阶段返回零速度,等待状态机切换到力位控制
                    return np.zeros(12)

                # 其他阶段返回伺服速度指令
                return np.concatenate([servo_command, np.zeros(6)])

        except Exception as e:
            self.logger.error(
                "[视觉伺服] 视觉伺服处理错误 | 状态=%s | 错误=%s",
                self.state_machine.current_state.name,
                e,
                exc_info=True,
            )

        return np.zeros(12)

    def _update_dual_arm_coordinator_params(self):
        """更新双臂协调器参数"""
        # CONVERGED 阶段不需要更新双臂协调器参数
        if self.servo_controller.current_stage == VisualServoStage.CONVERGED:
            self.logger.debug("[双臂协调vs] CONVERGED阶段,跳过参数更新")
            return

        # 检查当前阶段是否有配置
        if (
            self.servo_controller.current_stage
            not in self.servo_controller.stage_configs
        ):
            self.logger.warning(
                "[双臂协调vs] 当前阶段没有配置: %s",
                self.servo_controller.current_stage.value,
            )
            return

        current_config = self.servo_controller.stage_configs[
            self.servo_controller.current_stage
        ]

        # 更新双臂协调器的目标偏移和PID参数
        self.dual_arm_coordinator.target_offset = current_config.dual_arm_offset
        self.dual_arm_coordinator.kp_position = current_config.dual_arm_kp
        self.dual_arm_coordinator.ki_position = current_config.dual_arm_ki
        self.dual_arm_coordinator.kd_position = current_config.dual_arm_kd
        self.dual_arm_coordinator.max_velocity = current_config.dual_arm_max_velocity

        self.logger.info(
            "[双臂协调vs] 参数已更新 | 阶段=%s | 间距=%.1fmm | Kp=%.2f | Ki=%.3f | Kd=%.2f",
            self.servo_controller.current_stage.value,
            current_config.dual_arm_offset[0],
            current_config.dual_arm_kp,
            current_config.dual_arm_ki,
            current_config.dual_arm_kd,
        )

    def _estimate_ball_distance(
        self, pixel_radius: float, focal_length: float
    ) -> Optional[float]:
        """估计球的距离"""
        if pixel_radius <= 0:
            return None
        return (self.config.ball_real_diameter * focal_length) / (2.0 * pixel_radius)

    async def _send_control_commands(
        self, velocity_command: np.ndarray, current_master_pose: List[float]
    ):
        """发送控制指令"""
        try:
            if self.current_control_mode == ControlMode.VELOCITY:
                # 发送主机械臂指令
                success_master = self.robot_master.send_velocity_command(
                    velocity_command.tolist(), self.config.control_dt
                )

                # 计算从机械臂指令
                if self.state_machine.is_in_state(SystemState.VISUAL_SERVO):
                    current_slave_pose = self.robot_slave.get_current_pose()
                    slave_velocity = self.dual_arm_coordinator.compute_slave_velocity(
                        master_pose=np.array(current_master_pose),
                        slave_pose=np.array(current_slave_pose),
                    )

                    slave_command = np.concatenate([slave_velocity, np.zeros(6)])
                    # 同步XYZ轴速度
                    slave_command[:3] += velocity_command[:3]

                elif self.state_machine.is_in_state(SystemState.SEARCHING):
                    # 搜索时也启用双臂协调,保持合适间距
                    current_slave_pose = self.robot_slave.get_current_pose()
                    slave_velocity = self.dual_arm_coordinator.compute_slave_velocity(
                        master_pose=np.array(current_master_pose),
                        slave_pose=np.array(current_slave_pose),
                    )

                    slave_command = np.concatenate([slave_velocity, np.zeros(6)])
                    # 同步XYZ轴速度
                    slave_command[:3] += velocity_command[:3]

                elif self.state_machine.is_in_state(SystemState.RESETTING):
                    # 重置状态下也启用双臂协调,保持280mm间距
                    current_slave_pose = self.robot_slave.get_current_pose()
                    slave_velocity = self.dual_arm_coordinator.compute_slave_velocity(
                        master_pose=np.array(current_master_pose),
                        slave_pose=np.array(current_slave_pose),
                    )

                    slave_command = np.concatenate([slave_velocity, np.zeros(6)])
                    # 同步XYZ轴速度
                    slave_command[:3] += velocity_command[:3]

                else:
                    slave_command = velocity_command

                success_slave = self.robot_slave.send_velocity_command(
                    slave_command.tolist(), self.config.control_dt
                )

                if not (success_master and success_slave):
                    self.logger.warning(
                        "[机械臂] 控制指令发送失败 | Master=%s | Slave=%s",
                        "成功" if success_master else "失败",
                        "成功" if success_slave else "失败",
                    )

                # if not (success_master):
                #     self.logger.warning(
                #         "[机械臂] 控制指令发送失败 | Master=%s | Slave=%s",
                #         "成功" if success_master else "失败",
                #     )

        except Exception as e:
            raise RobotControlException(f"发送控制指令失败: {e}")

    def _display_results(self, ball_result: Dict, frames: Dict):
        """显示结果(增强版,显示多阶段信息)"""
        # 使用原始彩色图像作为显示基础
        display_image = frames["color"].copy()
        current_fps = self.fps_counter.update()

        # 如果检测结果包含绘制的图像,使用它
        if (
            ball_result.get("image") is not None
            and ball_result["image"].shape == display_image.shape
        ):
            display_image = ball_result["image"]
        else:
            # 手动绘制检测结果
            if ball_result["count"] > 0:
                for center in ball_result["centers"]:
                    x, y, radius = center
                    cv2.circle(
                        display_image, (int(x), int(y)), int(radius), (0, 255, 0), 2
                    )
                    cv2.circle(display_image, (int(x), int(y)), 2, (0, 0, 255), 3)
                    cv2.putText(
                        display_image,
                        f"({int(x)}, {int(y)})",
                        (int(x + radius + 5), int(y)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (255, 255, 255),
                        1,
                    )

        # 如果有安全状态信息且在视觉伺服状态,叠加安全区域显示
        # Debug日志:判断条件
        has_safe_status = self.last_safe_status is not None
        is_visual_servo = self.state_machine.is_in_state(SystemState.VISUAL_SERVO)

        self.logger.debug(
            "[安全显示Debug] 条件检查 | has_safe_status=%s | is_visual_servo=%s | current_state=%s",
            has_safe_status,
            is_visual_servo,
            self.state_machine.current_state.name,
        )

        if has_safe_status:
            self.logger.debug(
                "[安全显示Debug] last_safe_status内容: %s", self.last_safe_status
            )

        if has_safe_status and is_visual_servo:
            self.logger.debug("[安全显示Debug] ✓ 条件满足,绘制安全区域覆盖层")
            display_image = self.visualizer.draw_safety_zone_overlay(
                display_image,
                self.last_safe_status,
                self.safe_zone_checker,
            )
        else:
            if not has_safe_status:
                self.logger.debug(
                    "[安全显示Debug] ✗ 条件不满足: last_safe_status为None"
                )
            if not is_visual_servo:
                self.logger.debug("[安全显示Debug] ✗ 条件不满足: 不在VISUAL_SERVO状态")

        # 获取阶段信息
        stage_info = self.servo_controller.get_current_stage_info()

        # 添加状态信息
        info_texts = [
            f"FPS: {current_fps:.1f}",
            f"Detection Mode: {ball_result['mode_used']}",
            f"Ball Count: {ball_result['count']}",
            # f"Process Time: {ball_result['processing_time']:.1f}ms",
            f"System State: {self.state_machine.current_state.name}",
            # f"Control Mode: {self.current_control_mode.value}",
            f"Consecutive Detect: {self.consecutive_ball_detections}/{self.config.ball_detection_threshold}",
        ]

        # 添加多阶段信息
        if self.state_machine.is_in_state(SystemState.VISUAL_SERVO):
            info_texts.extend(
                [
                    f"VS Stage: {stage_info['stage'].upper()}",
                    f"Stage Progress: {stage_info['transition_progress']}",
                    f"Dual Arm Offset: {stage_info['dual_arm_offset']:.1f}mm",
                    f"Translation Error: {stage_info['translation_error']:.1f}mm (Threshold: {stage_info['error_threshold']:.1f}mm)",
                ]
            )

        # 绘制半透明状态信息背景
        overlay = display_image.copy()
        info_bg_height = len(info_texts) * 25 + 20
        cv2.rectangle(overlay, (5, 5), (500, info_bg_height), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.3, display_image, 0.7, 0, display_image)

        for i, text in enumerate(info_texts):
            cv2.putText(
                display_image,
                text,
                (10, 30 + i * 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (255, 255, 0),
                2,
            )

        # 显示系统状态颜色指示器
        state_colors = {
            SystemState.INITIALIZING: (128, 128, 128),  # 灰色
            SystemState.IDLE: (255, 255, 255),  # 白色
            SystemState.SEARCHING: (0, 255, 255),  # 黄色
            SystemState.VISUAL_SERVO: (0, 255, 0),  # 绿色
            SystemState.FORCE_POSITION_CONTROL: (255, 0, 255),  # 紫色
            SystemState.RESETTING: (255, 165, 0),  # 橙色
            SystemState.WAITING: (255, 255, 0),  # 黄色
            SystemState.EMERGENCY_STOP: (0, 165, 255),  # 橙红色
            SystemState.ERROR: (0, 0, 255),  # 红色
        }

        current_color = state_colors.get(
            self.state_machine.current_state, (255, 255, 255)
        )
        cv2.circle(display_image, (820, 30), 15, current_color, -1)
        cv2.putText(
            display_image,
            "STATE",
            (750, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            current_color,
            1,
        )

        """   显示视觉伺服阶段指示器
        
        # if self.state_machine.is_in_state(SystemState.VISUAL_SERVO):
        #     stage_colors = {
        #         VisualServoStage.APPROACH: (0, 255, 255),  # 青色
        #         VisualServoStage.FINE_ADJUST: (255, 165, 0),  # 橙色
        #         VisualServoStage.GRASPING: (0, 255, 0),  # 绿色
        #         VisualServoStage.GRASPED: (255, 0, 255),  # 紫色
        #     }
        #     stage_color = stage_colors.get(
        #         self.servo_controller.current_stage, (255, 255, 255)
        #     )

        #     # 绘制阶段进度条
        #     h, w = display_image.shape[:2]
        #     stage_bg = display_image.copy()
        #     cv2.rectangle(stage_bg, (10, h - 150), (400, h - 50), (0, 0, 0), -1)
        #     cv2.addWeighted(stage_bg, 0.3, display_image, 0.7, 0, display_image)

        #     # 标题
        #     cv2.putText(
        #         display_image,
        #         f"Visual Servo Stage: {self.servo_controller.current_stage.value.upper()}",
        #         (15, h - 125),
        #         cv2.FONT_HERSHEY_SIMPLEX,
        #         0.6,
        #         stage_color,
        #         2,
        #     )

        #     # 阶段转换进度条
        #     # 处理GRASPED阶段没有配置的情况
        #     if self.servo_controller.current_stage in self.servo_controller.stage_configs:
        #         progress_value = (
        #             self.servo_controller.stage_transition_counter
        #             / self.servo_controller.stage_configs[
        #                 self.servo_controller.current_stage
        #             ].consecutive_frames_required
        #         ) * 100
        #     else:
        #         progress_value = 100.0  # GRASPED阶段默认显示100%
        #     progress_width = int(370 * progress_value / 100)
        #     cv2.rectangle(
        #         display_image,
        #         (15, h - 100),
        #         (15 + progress_width, h - 80),
        #         stage_color,
        #         -1,
        #     )
        #     cv2.rectangle(
        #         display_image, (15, h - 100), (385, h - 80), (255, 255, 255), 2
        #     )

        #     # 进度文本
        #     cv2.putText(
        #         display_image,
        #         f"Transition: {stage_info['transition_progress']} ({progress_value:.0f}%)",
        #         (15, h - 60),
        #         cv2.FONT_HERSHEY_SIMPLEX,
        #         0.5,
        #         (255, 255, 255),
        #         1,
        #     )
        """

        # 显示搜索进度
        if self.state_machine.is_in_state(SystemState.SEARCHING):
            if self.spiral_controller.is_searching():
                progress, current_idx, total_points = (
                    self.spiral_controller.get_progress()
                )

                # 绘制搜索进度条
                progress_bg = display_image.copy()
                cv2.rectangle(progress_bg, (10, 270), (400, 300), (0, 0, 0), -1)
                cv2.addWeighted(progress_bg, 0.3, display_image, 0.7, 0, display_image)

                # 进度条
                progress_width = int(380 * progress / 100)
                cv2.rectangle(
                    display_image,
                    (15, 275),
                    (15 + progress_width, 295),
                    (0, 255, 255),
                    -1,
                )
                cv2.rectangle(display_image, (15, 275), (395, 295), (255, 255, 255), 2)

                # 进度文本
                progress_text = (
                    f"Search Progress: {progress:.0f}% ({current_idx}/{total_points})"
                )
                cv2.putText(
                    display_image,
                    progress_text,
                    (15, 315),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 255),
                    2,
                )

                # 显示路径跟踪状态
                tracking_colors = {
                    PathTrackingState.STARTING: (255, 128, 0),
                    PathTrackingState.CRUISING: (0, 255, 255),
                    PathTrackingState.ENDING: (255, 255, 0),
                }
                tracking_color = tracking_colors.get(
                    self.spiral_controller.tracking_state, (255, 255, 255)
                )
                cv2.putText(
                    display_image,
                    f"Tracking: {self.spiral_controller.tracking_state.value}",
                    (15, 340),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    tracking_color,
                    1,
                )

        # 显示键盘控制提示
        h, w = display_image.shape[:2]

        if self.state_machine.is_in_state(SystemState.EMERGENCY_STOP):
            help_texts = [
                "=== EMERGENCY STOP ===",
                "C: Continue",
                "P: Previous State",
                "I: Return to IDLE",
                "ESC/Q: Exit",
            ]
        else:
            help_texts = [
                "ESC/Q: Exit",
                "R: Reset",
                "M: Switch Mode",
                "S: Adjust Scale",
                "X: Emergency Stop",
            ]

        help_bg = display_image.copy()
        cv2.rectangle(
            help_bg,
            (w - 200, h - len(help_texts) * 22 - 10),
            (w - 5, h - 5),
            (0, 0, 0),
            -1,
        )
        cv2.addWeighted(help_bg, 0.3, display_image, 0.5, 0, display_image)

        for i, help_text in enumerate(help_texts):
            cv2.putText(
                display_image,
                help_text,
                (w - 195, h - len(help_texts) * 20 + i * 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                (255, 255, 255),
                1,
            )

        # 创建无边框窗口（只在第一次调用时创建）
        window_name = "Dual-Arm Multi-Stage Visual Servo System"
        if not hasattr(self, "_window_created"):
            cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
            # 设置窗口属性：去掉标题栏和边框
            cv2.setWindowProperty(
                window_name, cv2.WINDOW_NORMAL, cv2.WINDOW_GUI_NORMAL
            )
            cv2.setWindowProperty(
                window_name, cv2.WND_PROP_AUTOSIZE, cv2.WINDOW_AUTOSIZE
            )
            # 设置窗口置顶 (Always on Top)
            cv2.setWindowProperty(window_name, cv2.WND_PROP_TOPMOST, 1)
            self._window_created = True

        height, width = display_image.shape[:2]
        new_width = int(width * 0.8)
        new_height = int(height * 0.8)
        resized_img = cv2.resize(display_image,(new_width, new_height), interpolation=cv2.INTER_AREA)

        cv2.imshow(window_name, resized_img)
        # 设置窗口位置 (x, y) - 从屏幕左上角的偏移量(像素)
        cv2.moveWindow(window_name, 80, 600)

    def _handle_keyboard_input(self) -> bool:
        """处理键盘输入,返回True表示退出"""
        key = cv2.waitKey(1) & 0xFF

        if key == 27 or key == ord("q"):  # ESC或Q键退出
            return True
        elif key == ord("r"):  # 重置
            self.fps_counter.reset()
            self.error_handler.reset_error_count()
            self.logger.info("[系统] 系统已手动重置 | FPS计数器已清零 | 错误计数已清零")
        elif key == ord("m"):  # 切换检测模式
            modes = ["auto", "contour", "edcircles"]
            current_idx = modes.index(self.current_detection_mode)
            self.current_detection_mode = modes[(current_idx + 1) % len(modes)]
            self.logger.info("[视觉] 切换检测模式: %s", self.current_detection_mode)
        elif key == ord("s"):  # 调整缩放系数
            scales = [0.25, 0.5, 0.75, 1.0]
            current_idx = (
                scales.index(self.scale_factor) if self.scale_factor in scales else 1
            )
            self.scale_factor = scales[(current_idx + 1) % len(scales)]
            self.logger.info("[视觉] 调整缩放系数: %.2f", self.scale_factor)
        elif key == ord("x"):  # 紧急停止
            self._emergency_stop()
        elif key == ord("c"):  # 从紧急停止状态继续
            if self.state_machine.is_in_state(SystemState.EMERGENCY_STOP):
                self._resume_from_emergency_stop()
        elif key == ord("p"):  # 从紧急停止恢复到上一个状态
            if self.state_machine.is_in_state(SystemState.EMERGENCY_STOP):
                self._restore_previous_state()
        elif key == ord("i"):  # 从紧急停止回到IDLE
            if self.state_machine.is_in_state(SystemState.EMERGENCY_STOP):
                self._return_to_idle()

        return False

    def _emergency_stop(self):
        """紧急停止"""
        if self.state_machine.is_in_state(SystemState.EMERGENCY_STOP):
            return

        self.logger.warning("[系统] ========== 紧急停止激活 ==========")

        # 保存当前状态
        self.previous_state_before_emergency = self.state_machine.current_state

        # 停止所有控制器
        self.spiral_controller.stop_search()
        self.servo_controller.reset()

        # 发送零速度指令
        zero_command = [0] * 12
        try:
            if self.robot_master:
                self.robot_master.send_velocity_command(
                    zero_command, self.config.control_dt
                )
            if self.robot_slave:
                self.robot_slave.send_velocity_command(
                    zero_command, self.config.control_dt
                )
        except:
            pass

        # 切换到紧急停止状态
        self.state_machine.current_state = SystemState.EMERGENCY_STOP
        self.logger.warning(
            "[系统] 系统已进入紧急停止状态 | 之前状态=%s",
            (
                self.previous_state_before_emergency.name
                if self.previous_state_before_emergency
                else "无"
            ),
        )
        self.logger.info(
            "[系统] 紧急停止选项: [C]继续(IDLE) | [P]恢复上一状态 | [I]回到IDLE | [ESC]退出"
        )

    def _resume_from_emergency_stop(self):
        """从紧急停止状态继续 (进入IDLE)"""
        self.logger.info("[系统] 从紧急停止恢复,进入IDLE状态")
        self.state_machine.current_state = SystemState.IDLE
        self.previous_state_before_emergency = None

    def _restore_previous_state(self):
        """恢复到紧急停止前的状态"""
        if self.previous_state_before_emergency:
            self.logger.info(
                "[系统] 恢复到紧急停止前的状态: %s",
                self.previous_state_before_emergency.name,
            )
            self.state_machine.current_state = self.previous_state_before_emergency
            self.previous_state_before_emergency = None

            # 如果恢复到搜索状态,重新开始搜索
            if self.state_machine.is_in_state(SystemState.SEARCHING):
                self._start_searching()
        else:
            self.logger.warning("[系统] 没有保存的上一状态,切换到IDLE")
            self.state_machine.current_state = SystemState.IDLE

    def _return_to_idle(self):
        """从紧急停止返回到IDLE状态"""
        self.logger.info("[系统] 从紧急停止返回到IDLE状态")
        self.state_machine.current_state = SystemState.IDLE
        self.previous_state_before_emergency = None

    async def _cleanup_resources(self):
        """清理资源"""
        self.logger.info("[系统] ========== 开始清理系统资源 ==========")

        try:
            # 关闭显示窗口
            cv2.destroyAllWindows()

            # 停止机械臂
            if self.robot_master:
                for attempt in range(1, 4):
                    try:
                        self.robot_master.robot.emi_stop()
                        self.logger.info(
                            "[机械臂] Master EMI已停止 | 尝试次数=%d", attempt
                        )
                        break
                    except Exception as e:
                        if attempt < 3:
                            self.logger.warning(
                                "[机械臂] Master EMI停止失败 | 尝试=%d/3 | 错误=%s",
                                attempt,
                                e,
                            )
                            await trio.sleep(0.5)
                        else:
                            self.logger.error(
                                "[机械臂] Master EMI停止失败(所有尝试均失败) | 错误=%s",
                                e,
                                exc_info=True,
                            )

            if self.robot_slave:
                for attempt in range(1, 4):
                    try:
                        self.robot_slave.robot.emi_stop()
                        self.logger.info(
                            "[机械臂] Slave EMI已停止 | 尝试次数=%d", attempt
                        )
                        break
                    except Exception as e:
                        if attempt < 3:
                            self.logger.warning(
                                "[机械臂] Slave EMI停止失败 | 尝试=%d/3 | 错误=%s",
                                attempt,
                                e,
                            )
                            await trio.sleep(0.5)
                        else:
                            self.logger.error(
                                "[机械臂] Slave EMI停止失败(所有尝试均失败) | 错误=%s",
                                e,
                                exc_info=True,
                            )

            # 断开机械臂
            if self.robot_master:
                try:
                    self.robot_master.disconnect()
                except:
                    pass

            if self.robot_slave:
                try:
                    self.robot_slave.disconnect()
                except:
                    pass

            # 关闭相机
            if self.camera:
                self.camera.close()

            # 关闭UDP广播
            if self.udp_broadcaster:
                self.udp_broadcaster.close()

            self.logger.info("[系统] ========== 资源清理完成 ==========")

            await trio.sleep(3)

        except Exception as e:
            self.logger.error("[系统] 资源清理错误: %s", e, exc_info=True)


# ====================== 主程序入口 ======================


async def main():
    """主程序"""

    # 创建系统配置
    config = SystemConfig()

    # 创建并启动系统
    system = DualArmVisualServoSystem(config)

    try:
        await system.run_main_loop()
    except Exception as e:
        system.logger.critical("[系统] 系统运行异常: %s", e, exc_info=True)
    finally:
        system.logger.info("[系统] ========== 程序结束 ==========")


if __name__ == "__main__":
    trio.run(main)
