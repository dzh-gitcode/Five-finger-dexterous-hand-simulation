# -*- coding: utf-8 -*-
# 灵巧手三维仿真与姿态控制平台

import sys
import math
import warnings
warnings.filterwarnings(
    "ignore",
    message="sipPyTypeDict\(\) is deprecated.*",
    category=DeprecationWarning,
)
import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QHBoxLayout, QVBoxLayout, QSlider, QLabel, QGroupBox,
    QPushButton, QScrollArea, QFrame, QComboBox, QGridLayout,
    QCheckBox, QToolButton
)
from PyQt5.QtCore import Qt

# =========================
# 机械/科技风 视觉参数
# =========================

# 1. 配色方案 (RGB)
# 机械外壳：冷调亮银色
MECH_SHELL_COLOR = (210, 220, 230)
# 关节/连接件：深灰/碳纤维色
MECH_JOINT_COLOR = (40, 45, 50)
# 传感器/指尖：高亮青色 (科技感光效)
SCI_FI_ACCENT = (0, 255, 240)
# 手掌基座：深金属色
PALM_COLOR = (60, 70, 80)

# 背景色：深空灰蓝
BG_COLOR = (15, 20, 30)

# 2. 尺寸参数 (单位：m，保持比例)
FINGER_LEN_PROX = 0.040
FINGER_LEN_MID = 0.025
FINGER_LEN_DIST = 0.022

# 机械手指可以做得稍微棱角分明或细一点
FINGER_THICK_PROX = 0.010
FINGER_THICK_MID = 0.009
FINGER_THICK_DIST = 0.008

FINGER_LENGTH_SCALE = {
    "小拇指": 0.80,
    "无名指": 0.95,
    "中指": 1.02,
    "食指": 0.93,
}

# 手掌尺寸（用于更像“人手”的掌心/掌根）
PALM_LEN = 0.088   # X方向（从掌根到指根）
PALM_WID = 0.070   # Y方向（手掌宽度）
PALM_THK = 0.020   # Z方向（厚度）

# 渲染精度
SPHERE_SLICES = 24
SPHERE_STACKS = 16
CYLINDER_SLICES = 16

# 弯曲分配系数 (保持级联弯曲逻辑)
FLEX_RATIOS = (0.50, 0.60, 0.45) 


def _deg2rad(d):
    return math.radians(float(d))

def _rot_z(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)

def _rot_y(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)

def _rot_x(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)

def _apply(R, v):
    return (R @ np.array(v, dtype=float).reshape(3, 1)).reshape(3)


class DexterousHand3DSim(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("灵巧手仿真系统")
        self.setGeometry(100, 100, 1300, 850)

        # 核心状态
        self.degrees = [0.0 for _ in range(7)]
        self.finger_parts = {}
        self.palm_pad_item = None
        self.wrist_item = None
        self.palm_connectors = {}

        # 掌板（更像“方形手掌”）
        self.palm_plate_item = None

        self._init_ui()
        self._init_3d_scene()

    def _init_ui(self):
        central_widget = QWidget()
        central_widget.setObjectName("central")
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)
        main_layout.setContentsMargins(12, 12, 12, 12)
        main_layout.setSpacing(12)

        control_panel = QFrame()
        control_panel.setObjectName("controlPanel")
        control_panel.setFixedWidth(310)
        control_layout = QVBoxLayout(control_panel)
        control_layout.setContentsMargins(14, 14, 14, 14)
        control_layout.setSpacing(10)

        title = QLabel("DEXTEROUS HAND")
        title.setObjectName("appTitle")
        title.setAlignment(Qt.AlignCenter)
        subtitle = QLabel("7-DOF REAL-TIME CONTROL")
        subtitle.setObjectName("appSubtitle")
        subtitle.setAlignment(Qt.AlignCenter)
        control_layout.addWidget(title)
        control_layout.addWidget(subtitle)

        # 状态卡片
        status_frame = QFrame()
        status_frame.setObjectName("statusFrame")
        status_layout = QHBoxLayout(status_frame)
        status_layout.setContentsMargins(10, 8, 10, 8)
        self.status_label = QLabel("●  READY")
        self.status_label.setObjectName("statusReady")
        self.angle_sum_label = QLabel("AVG  0.0°")
        self.angle_sum_label.setObjectName("statusMetric")
        status_layout.addWidget(self.status_label)
        status_layout.addStretch()
        status_layout.addWidget(self.angle_sum_label)
        control_layout.addWidget(status_frame)

        # 姿态预设
        preset_group = QGroupBox("姿态预设")
        preset_layout = QGridLayout(preset_group)
        preset_layout.setSpacing(8)
        presets = [
            ("张开", self._set_open_hand), ("握拳", self._set_grip),
            ("捏取", self._set_pinch), ("指向", self._set_point),
        ]
        for index, (text, callback) in enumerate(presets):
            button = QPushButton(text)
            button.setObjectName("presetButton")
            button.clicked.connect(callback)
            preset_layout.addWidget(button, index // 2, index % 2)
        control_layout.addWidget(preset_group)

        # 自由度滑块（放入滚动区）
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll_content = QWidget()
        scroll_layout = QVBoxLayout(scroll_content)
        scroll_layout.setContentsMargins(0, 0, 4, 0)
        scroll_layout.setSpacing(8)

        self.degree_names = [
            "小拇指弯曲", "无名指弯曲", "中指弯曲", "食指弯曲",
            "大拇指旋转", "大拇指弯曲2", "大拇指弯曲1"
        ]
        self.slider_widgets = []

        for i, name in enumerate(self.degree_names):
            group_box = QGroupBox(name)
            group_box.setObjectName("servoGroup")
            group_layout = QVBoxLayout(group_box)
            group_layout.setContentsMargins(10, 12, 10, 8)

            top_layout = QHBoxLayout()
            tag = QLabel(f"DOF-{i + 1:02d}")
            tag.setObjectName("dofTag")
            angle_label = QLabel("0°")
            angle_label.setObjectName("angleValue")
            top_layout.addWidget(tag)
            top_layout.addStretch()
            top_layout.addWidget(angle_label)

            slider = QSlider(Qt.Horizontal)
            slider.setRange(0, 180)
            slider.setValue(0)
            slider.setObjectName("servoSlider")
            slider.valueChanged.connect(
                lambda value, idx=i, lbl=angle_label: self._on_slider_change(value, idx, lbl)
            )

            group_layout.addLayout(top_layout)
            group_layout.addWidget(slider)
            scroll_layout.addWidget(group_box)
            self.slider_widgets.append((slider, angle_label))

        scroll_layout.addStretch()
        scroll.setWidget(scroll_content)
        control_layout.addWidget(scroll, stretch=1)

        # 全局操作与场景开关
        action_layout = QHBoxLayout()
        random_button = QPushButton("随机姿态")
        reset_button = QPushButton("全部归零")
        random_button.setObjectName("actionButton")
        reset_button.setObjectName("actionButtonPrimary")
        random_button.clicked.connect(self._set_random_pose)
        reset_button.clicked.connect(self._reset_all)
        action_layout.addWidget(random_button)
        action_layout.addWidget(reset_button)
        control_layout.addLayout(action_layout)

        # 右侧视口
        viewport = QFrame()
        viewport.setObjectName("viewport")
        viewport_layout = QVBoxLayout(viewport)
        viewport_layout.setContentsMargins(8, 8, 8, 8)
        viewport_layout.setSpacing(6)

        view_toolbar = QFrame()
        view_toolbar.setObjectName("viewToolbar")
        toolbar_layout = QHBoxLayout(view_toolbar)
        toolbar_layout.setContentsMargins(8, 5, 8, 5)
        toolbar_layout.setSpacing(5)
        scene_label = QLabel("实时 3D 视图")
        scene_label.setObjectName("sceneTitle")
        toolbar_layout.addWidget(scene_label)
        toolbar_layout.addStretch()

        for text, callback in (
            ("透视", lambda: self._set_camera("perspective")),
            ("俯视", lambda: self._set_camera("top")),
            ("正面", lambda: self._set_camera("front")),
        ):
            button = QPushButton(text)
            button.setObjectName("viewButton")
            button.setFixedHeight(28)
            button.clicked.connect(callback)
            toolbar_layout.addWidget(button)

        display_group = QFrame()
        display_group.setObjectName("displayGroup")
        display_layout = QHBoxLayout(display_group)
        display_layout.setContentsMargins(4, 2, 4, 2)
        display_layout.setSpacing(3)

        display_label = QLabel("辅助")
        display_label.setObjectName("displayLabel")
        display_layout.addWidget(display_label)

        self.axis_check = QToolButton()
        self.grid_check = QToolButton()
        self.axis_check.setText("坐标轴")
        self.grid_check.setText("网格")
        for toggle in (self.axis_check, self.grid_check):
            toggle.setCheckable(True)
            toggle.setChecked(True)
            toggle.setObjectName("displayToggle")
            toggle.setToolButtonStyle(Qt.ToolButtonTextOnly)
            toggle.setFixedHeight(26)

        self.axis_check.toggled.connect(self._toggle_axis)
        self.grid_check.toggled.connect(self._toggle_grid)
        display_layout.addWidget(self.axis_check)
        display_layout.addWidget(self.grid_check)
        toolbar_layout.addWidget(display_group)
        viewport_layout.addWidget(view_toolbar)

        self.gl_widget = gl.GLViewWidget()
        self.gl_widget.setBackgroundColor(pg.mkColor(*BG_COLOR))
        self.gl_widget.setCameraPosition(distance=0.35, elevation=30, azimuth=-45)
        viewport_layout.addWidget(self.gl_widget, stretch=1)

        main_layout.addWidget(control_panel)
        main_layout.addWidget(viewport, stretch=1)

        self._apply_stylesheet()

    def _get_sphere_mesh(self, radius, color):
        """生成关节球"""
        md = gl.MeshData.sphere(rows=SPHERE_STACKS, cols=SPHERE_SLICES, radius=radius)
        mesh = gl.GLMeshItem(
            meshdata=md,
            color=pg.glColor(color),
            smooth=True,
            shader='shaded',
            glOptions='opaque'
        )
        return mesh

    def _get_cylinder_mesh(self, radius_root, radius_tip, length, color):
        """生成指骨圆柱"""
        md = gl.MeshData.cylinder(rows=SPHERE_STACKS, cols=CYLINDER_SLICES, radius=[1.0, 1.0], length=1.0)
        mesh = gl.GLMeshItem(
            meshdata=md,
            color=pg.glColor(color),
            smooth=True,            shader='shaded', # 开启光照以体现金属质感
            glOptions='opaque'
        )
        return mesh

    def _get_rounded_palm_mesh(self, length_x: float, width_y: float, thickness_z: float, radius: float, color):
        """
        生成圆角矩形掌板（挤出厚度）
        length_x: X方向长度（掌根到指根的高度）
        width_y: Y方向宽度（小拇指到大拇指的宽度）
        thickness_z: Z方向厚度
        """
        length_x = float(max(1e-6, length_x))
        width_y = float(max(1e-6, width_y))
        thickness_z = float(max(1e-6, thickness_z))

        r = float(max(0.0, min(radius, 0.49 * min(length_x, width_y))))

        # 轮廓在XY平面，中心在(0,0)
        half_x = length_x * 0.5
        half_y = width_y * 0.5

        # 角点圆弧采样密度
        arc_steps = 8

        def arc(cx, cy, a0, a1):
            return [
                (cx + r * math.cos(t), cy + r * math.sin(t))
                for t in np.linspace(a0, a1, arc_steps, endpoint=True)
            ]

        pts = []
        if r <= 1e-9:
            pts = [
                (half_x, half_y),
                (half_x, -half_y),
                (-half_x, -half_y),
                (-half_x, half_y),
            ]
        else:
            # 逆时针闭合（保证法线正确）：右上 -> 右下 -> 左下 -> 左上
            pts += arc(half_x - r, half_y - r, 0.0, math.pi / 2.0)[::-1]                    # 右上角
            pts += arc(half_x - r, -half_y + r, -math.pi / 2.0, 0.0)[::-1]                  # 右下角
            pts += arc(-half_x + r, -half_y + r, math.pi, 3.0 * math.pi / 2.0)[::-1]        # 左下角
            pts += arc(-half_x + r, half_y - r, math.pi / 2.0, math.pi)[::-1]               # 左上角

        # 去掉可能的重复点
        poly = []
        for p in pts:
            if not poly or (abs(poly[-1][0] - p[0]) > 1e-9 or abs(poly[-1][1] - p[1]) > 1e-9):
                poly.append(p)
        if len(poly) >= 2 and abs(poly[0][0] - poly[-1][0]) < 1e-9 and abs(poly[0][1] - poly[-1][1]) < 1e-9:
            poly.pop()

        n = len(poly)
        top_z = thickness_z * 0.5
        bot_z = -thickness_z * 0.5

        verts = []
        faces = []

        # 顶面和底面顶点
        for x, y in poly:
            verts.append([x, y, top_z])
        for x, y in poly:
            verts.append([x, y, bot_z])

        # 顶面三角化（逆时针，法线向上）
        for i in range(1, n - 1):
            faces.append([0, i, i + 1])

        # 底面三角化（顺时针，法线向下）
        for i in range(1, n - 1):
            faces.append([n, n + i + 1, n + i])

        # 侧面
        for i in range(n):
            j = (i + 1) % n
            faces.append([i, n + i, n + j])
            faces.append([i, n + j, j])

        md = gl.MeshData(vertexes=np.array(verts, dtype=float), faces=np.array(faces, dtype=int))
        return gl.GLMeshItem(meshdata=md, color=pg.glColor(color), smooth=True, shader='shaded', glOptions='opaque')

    def _init_3d_scene(self):
        # 科技感网格地板
        self.grid_item = gl.GLGridItem()
        self.grid_item.setSize(x=0.4, y=0.4)
        self.grid_item.setSpacing(x=0.02, y=0.02)
        self.grid_item.setColor(pg.mkColor(0, 255, 240, 80))
        self.gl_widget.addItem(self.grid_item)

        self.axis_item = gl.GLAxisItem()
        self.axis_item.setSize(x=0.08, y=0.08, z=0.08)
        self.gl_widget.addItem(self.axis_item)

        # 1. 机械手掌（圆角掌板：更接近图片红框的手掌轮廓，四边非直边）
        # 掌板主体（圆角矩形挤出），位置/尺寸在 _update_3d_hand_model 中动态计算
        self.palm_plate_item = self._get_rounded_palm_mesh(1.0, 1.0, 1.0, radius=0.25, color=PALM_COLOR)
        self.gl_widget.addItem(self.palm_plate_item)

        # 鱼际/掌根垫（原为椭圆球体，位于掌板中央 —— 已去除）
        # 之前用 sphere 作为掌垫会在掌板中间产生一个椭圆物体，用户要求移除它。
        # 因此不再创建该 mesh，保持 palm_pad_item 为 None，相关更新逻辑已有保护判断。
        self.palm_pad_item = None

        # 腕部连接（短圆柱）
        # self.wrist_item = self._get_cylinder_mesh(PALM_WID * 0.22, PALM_WID * 0.22, 1.0, MECH_JOINT_COLOR)
        # self.gl_widget.addItem(self.wrist_item)


        # 2. 初始化手指
        finger_names = ["小拇指", "无名指", "中指", "食指", "大拇指"]
        
        for name in finger_names:
            is_thumb = (name == "大拇指")
            scale = 1.0 if is_thumb else FINGER_LENGTH_SCALE[name]
            
            if is_thumb:
                seg_lens = [0.035, 0.028]
                seg_rads = [0.011, 0.010]
                joint_count = 2
            else:
                seg_lens = [FINGER_LEN_PROX * scale, FINGER_LEN_MID * scale, FINGER_LEN_DIST * scale]
                seg_rads = [FINGER_THICK_PROX, FINGER_THICK_MID, FINGER_THICK_DIST]
                joint_count = 3

            finger_data = {"joints": [], "segments": [], "meta": []}

            for i in range(joint_count):
                # 关节球 (深色，模拟电机/连接轴)
                r_joint = seg_rads[i] * 1.1 
                joint = self._get_sphere_mesh(r_joint, MECH_JOINT_COLOR)
                self.gl_widget.addItem(joint)
                finger_data["joints"].append(joint)

                # 指骨 (亮银色)
                seg_mesh = self._get_cylinder_mesh(seg_rads[i], seg_rads[i], 1.0, MECH_SHELL_COLOR)
                self.gl_widget.addItem(seg_mesh)
                finger_data["segments"].append(seg_mesh)

                finger_data["meta"].append({"len": seg_lens[i], "rad": seg_rads[i]})

            # 机械指尖 (发光青色)
            tip_mesh = self._get_sphere_mesh(seg_rads[-1] * 0.9, SCI_FI_ACCENT)
            self.gl_widget.addItem(tip_mesh)
            finger_data["joints"].append(tip_mesh)

            self.finger_parts[name] = finger_data

            # 掌-指连接件：从掌心连接到第一关节（可视化“连在一起”）
            conn_radius = seg_rads[0] * 0.55
            conn = self._get_cylinder_mesh(conn_radius, conn_radius, 1.0, MECH_JOINT_COLOR)
            self.gl_widget.addItem(conn)
            self.palm_connectors[name] = conn

        self._update_3d_hand_model()

    def _on_slider_change(self, value, idx, label):
        self.degrees[idx] = float(value)
        label.setText(f"{value}°")
        self._update_status()
        self._update_3d_hand_model()

    def _get_bases(self):
        # 机械手掌的连接点布局（模拟人手：四指在掌上缘排布，大拇指在左下角更远一些）
        bases = {
            "小拇指": (0.020, -0.034, 0.003),
            "无名指": (0.028, -0.014, 0.003),
            "中指":   (0.030,  0.008, 0.003),
            "食指":   (0.026,  0.030, 0.003),
            # 大拇指：更靠左下、更远离四指；Z 抬高到更接近掌板/四指平面
            "大拇指": (-0.020, 0.050, 0.003)
        }
        return bases

    def _calculate_kinematics(self):
        d_pinky, d_ring, d_mid, d_index, d_thumb_rot, d_thumb_b2, d_thumb_b1 = [
            _deg2rad(d) for d in self.degrees
        ]
        
        coords = {}
        rotations = {}
        bases = self._get_bases()

        # === 普通四指 ===
        fingers = [
            ("小拇指", d_pinky, -12),
            ("无名指", d_ring, -4),
            ("中指",   d_mid, 0),
            ("食指",   d_index, 8)
        ]

        for name, bend_angle, splay_deg in fingers:
            parts = self.finger_parts[name]
            lens = [m["len"] for m in parts["meta"]]
            
            theta_mcp = bend_angle * FLEX_RATIOS[0]
            theta_pip = bend_angle * FLEX_RATIOS[1]
            theta_dip = bend_angle * FLEX_RATIOS[2]

            p0 = np.array(bases[name])
            R_base = _rot_z(math.radians(splay_deg))
            
            R1 = R_base @ _rot_y(-theta_mcp)
            p1 = p0 + _apply(R1, (lens[0], 0, 0))

            R2 = R1 @ _rot_y(-theta_pip)
            p2 = p1 + _apply(R2, (lens[1], 0, 0))

            R3 = R2 @ _rot_y(-theta_dip)
            p3 = p2 + _apply(R3, (lens[2], 0, 0))

            coords[name] = [p0, p1, p2, p3]
            rotations[name] = [(p1-p0, R1), (p2-p1, R2), (p3-p2, R3)]

        # === 大拇指 (已修复BUG) ===
        t_lens = [m["len"] for m in self.finger_parts["大拇指"]["meta"]]
        p0 = np.array(bases["大拇指"])
        
        # 基础姿态：张开
        R_base = _rot_z(math.radians(50)) @ _rot_y(math.radians(10))

        # 1. 旋转与弯曲1 (MCP)
        # BUG修复说明：
        # 之前的代码弯曲用的是 _rot_x，但指骨向量是沿X轴的，绕X轴旋转自身不会改变位置，所以看起来没反应。
        # 现改为 _rot_z (绕Z轴弯曲)，就像门铰链一样，能看到明显的摆动。
        
        # d_thumb_rot (旋转对掌): 绕 Y 轴调整朝向
        # d_thumb_b1  (第一节弯曲): 绕 Z 轴弯曲
        R1 = R_base @ _rot_y(-d_thumb_rot * 0.9) @ _rot_z(-d_thumb_b1)
        
        vec1 = _apply(R1, (t_lens[0], 0, 0))
        p1 = p0 + vec1

        # 2. 弯曲2 (IP)
        # 同样改为绕 Z 轴弯曲
        R2 = R1 @ _rot_z(-d_thumb_b2)
        vec2 = _apply(R2, (t_lens[1], 0, 0))
        p2 = p1 + vec2

        coords["大拇指"] = [p0, p1, p2]
        rotations["大拇指"] = [(p1-p0, R1), (p2-p1, R2)]

        return coords, rotations

    def _update_3d_hand_model(self):
        coords, rotations = self._calculate_kinematics()

        # 手掌按“方形掌板”重算：
        #  - 宽(Y)：包围所有指根（包含拇指），并加上边距
        #  - 高(X)：包围所有指根（包含拇指），并加上边距
        bases = self._get_bases()
        # 收集所有指根（包含拇指）以做稳定的包围盒计算
        all_names = ["小拇指", "无名指", "中指", "食指", "大拇指"]
        all_bases = np.array([bases[k] for k in all_names], dtype=float)

        # 计算轴向最小/最大，并加入小的外扩边距，保证掌板始终覆盖所有指根
        min_x = float(np.min(all_bases[:, 0]))
        max_x = float(np.max(all_bases[:, 0]))
        min_y = float(np.min(all_bases[:, 1]))
        max_y = float(np.max(all_bases[:, 1]))

        # 边距根据掌板尺寸系数设置（经验值，保证看起来自然）
        margin_x_front = PALM_LEN * 0.03   # 朝向指根的一侧
        margin_x_back = PALM_LEN * 0.08    # 掌根/腕部一侧留更多空间
        margin_y_left = PALM_WID * 0.16
        margin_y_right = PALM_WID * 0.05
        # 让掌板在拇指侧（bottom_x 方向）再多“下探”一些
        margin_x_thumb_extra = PALM_LEN * 0.40

        # 定义掌板边界
        top_x = max_x + margin_x_front   # 掌板靠近指根的上边
        bottom_x = min_x - (margin_x_back + margin_x_thumb_extra)  # 掌板靠近掌根的下边（额外超出拇指）
        left_y = min_y - margin_y_left       # Y最小为左侧（视图中可能为小拇指侧）
        right_y = max_y + margin_y_right      # Y最大为右侧（视图中可能为拇指侧）

        # 防止尺寸意外过小或方向错误
        if top_x <= bottom_x:
            top_x = bottom_x + PALM_LEN * 0.8
        if right_y <= left_y:
            right_y = left_y + PALM_WID * 0.8

        plate_len_x = max(PALM_LEN * 0.60, top_x - bottom_x)
        plate_wid_y = max(PALM_WID * 0.60, right_y - left_y)
        # 掌板厚度适度增大以便更好贴合几何
        plate_thk_z = PALM_THK * 0.60

        plate_center = np.array([
            (top_x + bottom_x) * 0.5,
            (left_y + right_y) * 0.5,
            float(np.mean(all_bases[:, 2])) + plate_thk_z * 0.05
        ], dtype=float)

        # 将本次计算的边界复用给后续代码（保持变量名兼容）
        palm_center = plate_center
        z_center = plate_center[2]

        # 更新掌板（用圆角网格替代硬边 box）
        if self.palm_plate_item is not None:
            # 圆角半径随掌板大小缩放
            corner_r = min(plate_len_x, plate_wid_y) * 0.18

            # 由于不同 mesh 尺寸需要重建，这里安全地替换 item
            try:
                self.gl_widget.removeItem(self.palm_plate_item)
            except Exception:
                pass

            self.palm_plate_item = self._get_rounded_palm_mesh(
                plate_len_x,
                plate_wid_y,
                plate_thk_z,
                radius=corner_r,
                color=PALM_COLOR,
            )
            # 先复位变换再平移到中心，避免累积变换
            self.palm_plate_item.resetTransform()
            self.palm_plate_item.translate(plate_center[0], plate_center[1], plate_center[2])
            self.gl_widget.addItem(self.palm_plate_item)

        # 兼容旧变量：供掌垫/腕部/连接件锚点使用

        # 更新掌垫（鱼际）：靠近拇指一侧（Y接近 left_y），并靠近上半部
        if self.palm_pad_item is not None:
            self.palm_pad_item.resetTransform()
            self.palm_pad_item.scale(PALM_LEN * 0.32, PALM_WID * 0.30, PALM_THK * 0.62)
            pad_center = np.array([
                bottom_x + plate_len_x * 0.45,
                left_y + plate_wid_y * 0.25,
                z_center + PALM_THK * 0.18
            ], dtype=float)
            self.palm_pad_item.translate(pad_center[0], pad_center[1], pad_center[2])

        # 腕部：从掌板下边向外延伸
        if self.wrist_item is not None:
            self.wrist_item.resetTransform()
            wrist_len = PALM_LEN * 0.45
            wrist_rad = PALM_WID * 0.18
            self.wrist_item.scale(wrist_rad, wrist_rad, wrist_len)
            self.wrist_item.rotate(90, 0, 1, 0)
            wrist_center = np.array([
                bottom_x - wrist_len * 0.55,
                plate_center[1],
                z_center - PALM_THK * 0.05
            ], dtype=float)
            self.wrist_item.translate(wrist_center[0], wrist_center[1], wrist_center[2])

        # 更新五指
        for name, parts in self.finger_parts.items():
            pts = coords[name]
            vecs_rots = rotations[name]

            # 更新关节
            for i, sphere in enumerate(parts["joints"]):
                sphere.resetTransform()
                pos = pts[i]
                sphere.translate(pos[0], pos[1], pos[2])

            # 更新指骨圆柱
            for i, cyl in enumerate(parts["segments"]):
                start_p = pts[i]
                vec, _ = vecs_rots[i]
                
                length = np.linalg.norm(vec)
                radius = parts["meta"][i]["rad"]

                cyl.resetTransform()
                
                # 几何对齐算法：将圆柱Z轴对齐到目标向量 vec
                cyl.scale(radius, radius, length) 
                
                v_z = np.array([0, 0, 1])
                v_target = vec / length if length > 0 else v_z
                
                axis = np.cross(v_z, v_target)
                axis_len = np.linalg.norm(axis)
                
                if axis_len > 1e-6:
                    axis = axis / axis_len
                    angle = math.degrees(math.acos(max(-1.0, min(1.0, np.dot(v_z, v_target)))))
                    cyl.rotate(angle, axis[0], axis[1], axis[2])
                elif v_target[2] < -0.5:
                    cyl.rotate(180, 1, 0, 0)
                
                cyl.translate(start_p[0], start_p[1], start_p[2])

            # 更新“掌-指连接件”，让第一关节看起来嵌在手掌上
            conn = self.palm_connectors.get(name)
            if conn is not None:
                # 拇指根部不显示连接圆柱（避免看起来从根部伸出一段圆柱）
                if name == "大拇指":
                    conn.resetTransform()
                    # 缩到极小并丢到远处，等效隐藏（GLMeshItem 无直接 visible 开关）
                    conn.scale(1e-6, 1e-6, 1e-6)
                    conn.translate(10.0, 10.0, 10.0)
                    continue

                p0 = pts[0]

                # 四指：从掌板上边缘表面出发，Y贴近各自指根
                anchor = np.array([
                    top_x,
                    p0[1],
                    z_center + plate_thk_z * 0.52
                ], dtype=float)

                vec = p0 - anchor
                length = float(np.linalg.norm(vec))
                if length < 1e-6:
                    length = 1e-6

                conn.resetTransform()
                conn_rad = parts["meta"][0]["rad"] * 0.55
                conn.scale(conn_rad, conn_rad, length)

                v_z = np.array([0, 0, 1], dtype=float)
                v_target = vec / length
                axis = np.cross(v_z, v_target)
                axis_len = float(np.linalg.norm(axis))
                if axis_len > 1e-6:
                    axis = axis / axis_len
                    angle = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(v_z, v_target))))))
                    conn.rotate(angle, axis[0], axis[1], axis[2])
                elif v_target[2] < -0.5:
                    conn.rotate(180, 1, 0, 0)

                conn.translate(anchor[0], anchor[1], anchor[2])


    def _apply_stylesheet(self):
        self.setStyleSheet("""
            QMainWindow, QWidget#central { background: #111722; color: #dce7f4; }
            QFrame#controlPanel { background: #171f2d; border: 1px solid #29384b; border-radius: 10px; }
            QLabel#appTitle { color: #67e8f9; font-size: 20px; font-weight: 700; letter-spacing: 2px; }
            QLabel#appSubtitle { color: #718096; font-size: 10px; letter-spacing: 1px; }
            QFrame#statusFrame { background: #111827; border: 1px solid #26374a; border-radius: 7px; }
            QLabel#statusReady { color: #56d9a0; font-size: 11px; font-weight: 700; }
            QLabel#statusMetric { color: #a6b5c7; font-family: Consolas; font-size: 11px; }
            QGroupBox { color: #b9c6d6; font-size: 12px; font-weight: 600; border: 1px solid #2b3a4d; border-radius: 7px; margin-top: 9px; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 6px; }
            QGroupBox#servoGroup { background: #151d29; }
            QLabel#dofTag { color: #718096; font-family: Consolas; font-size: 10px; }
            QLabel#angleValue { color: #67e8f9; font-family: Consolas; font-size: 14px; font-weight: 700; }
            QSlider::groove:horizontal { height: 5px; background: #273448; border-radius: 2px; }
            QSlider::sub-page:horizontal { background: qlineargradient(x1:0,y1:0,x2:1,y2:0, stop:0 #1689a7, stop:1 #67e8f9); border-radius: 2px; }
            QSlider::handle:horizontal { width: 13px; height: 13px; margin: -5px 0; border-radius: 7px; background: #e8fbff; border: 2px solid #67e8f9; }
            QPushButton { color: #dce7f4; background: #202c3d; border: 1px solid #34455a; border-radius: 6px; padding: 7px 10px; }
            QPushButton:hover { background: #294057; border-color: #4cb8ca; }
            QPushButton:pressed { background: #0d7588; }
            QPushButton#actionButtonPrimary { background: #13778a; border-color: #67e8f9; color: white; font-weight: 700; }
            QPushButton#viewButton { padding: 4px 9px; font-size: 11px; }
            QFrame#displayGroup { background: #111827; border: 1px solid #2b3a4d; border-radius: 6px; }
            QLabel#displayLabel { color: #718096; font-size: 10px; padding: 0 3px; }
            QToolButton#displayToggle { color: #99aabd; background: transparent; border: none; border-radius: 5px; padding: 3px 7px; font-size: 11px; }
            QToolButton#displayToggle:hover { background: #243449; color: #dce7f4; }
            QToolButton#displayToggle:checked { color: #67e8f9; background: #173f49; }
            QScrollArea { background: transparent; border: none; }
        """)

    def _sync_sliders(self):
        for index, (slider, label) in enumerate(self.slider_widgets):
            slider.blockSignals(True)
            slider.setValue(int(round(self.degrees[index])))
            slider.blockSignals(False)
            label.setText(f"{int(round(self.degrees[index]))}°")
        self._update_status()
        self._update_3d_hand_model()

    def _update_status(self):
        average = sum(self.degrees) / len(self.degrees)
        self.angle_sum_label.setText(f"AVG  {average:.1f}°")

    def _set_angles(self, angles):
        self.degrees = [float(value) for value in angles]
        self._sync_sliders()

    def _set_open_hand(self):
        self._set_angles([0, 0, 0, 0, 0, 0, 0])

    def _set_grip(self):
        self._set_angles([72, 75, 82, 68, 35, 58, 55])

    def _set_pinch(self):
        self._set_angles([10, 12, 15, 78, 65, 72, 68])

    def _set_point(self):
        self._set_angles([62, 65, 5, 58, 20, 18, 20])

    def _set_random_pose(self):
        import random
        pose = [random.randint(0, 180) for _ in range(7)]
        self._set_angles(pose)

    def _reset_all(self):
        self._set_open_hand()

    def _set_camera(self, mode):
        if mode == "top":
            self.gl_widget.setCameraPosition(distance=0.30, elevation=90, azimuth=0)
        elif mode == "front":
            self.gl_widget.setCameraPosition(distance=0.30, elevation=0, azimuth=0)
        else:
            self.gl_widget.setCameraPosition(distance=0.35, elevation=30, azimuth=-45)

    def _toggle_axis(self, checked):
        if hasattr(self, "axis_item"):
            self.axis_item.setVisible(bool(checked))

    def _toggle_grid(self, checked):
        if hasattr(self, "grid_item"):
            self.grid_item.setVisible(bool(checked))


if __name__ == "__main__":
    if hasattr(Qt, "AA_EnableHighDpiScaling"):
        QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    if hasattr(Qt, "AA_UseHighDpiPixmaps"):
        QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)

    app = QApplication(sys.argv)
    app.setApplicationName("灵巧手仿真系统")
    app.setOrganizationName("HandShowTest")

    window = DexterousHand3DSim()
    window.show()
    sys.exit(app.exec_())