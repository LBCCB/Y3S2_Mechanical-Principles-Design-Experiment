"""
MKS Robin Nano 空间定位机构控制程序 v2.0
============================================
用途：通过USB串口发送G-code指令，控制4个步进电机
硬件：MKS Robin Nano (V2/V3) + TMC2209(独立模式) + 42步进电机

v2.0 新增功能：
  - 轨迹文件加载与预编程执行（批量发送G-code，运动流畅不卡顿）
  - 轨迹执行自动计时（从喷嘴动到完成）
  - 样品块高度测量向导
  - 完整任务流程（一键执行：测量→定位→绘制）
  - 多条内置预设轨迹 + 轨迹文件支持

使用方法：
  1. MicroUSB线连接Robin Nano到电脑
  2. 给板子接12V/24V电源
  3. 运行：python robin_nano_control.py
  4. 按提示操作
"""

import serial
import serial.tools.list_ports
import time
import sys
import os
import re
import math

# ============================================================
# 轨迹文件格式说明
# ============================================================
# 每行一个点，格式: X,Y
# 以 # 开头的行为注释
# 坐标是相对于执行起点（喷嘴当前位置）的偏移量
# 不支持斜线（评分标准要求只有水平/垂直移动）
#
# 示例（30×30mm 正方形）:
#   0,0
#   30,0
#   30,30
#   0,30
#   0,0
# ============================================================


class RobinNano:
    """MKS Robin Nano USB串口控制器"""

    # ========== 机器参数 ==========
    MICROSTEPS = 16                  # 微步数（MS1=1, MS2=0 → 16微步）
    STEPS_PER_REV = 200 * MICROSTEPS # 3200 步/转

    # 传动参数
    LEADSCREW_PITCH = 4.0   # 滚珠丝杆导程(mm)
    PULLEY_TEETH = 20       # GT2同步带轮齿数
    BELT_PITCH = 2.0        # GT2同步带节距(mm)

    # 每mm步数
    PULLEY_CIRCUMFERENCE = PULLEY_TEETH * BELT_PITCH  # 40mm
    STEPS_PER_MM_XY = STEPS_PER_REV / PULLEY_CIRCUMFERENCE   # 80 step/mm
    STEPS_PER_MM_Z = STEPS_PER_REV / LEADSCREW_PITCH         # 800 step/mm

    # 运动速度 (mm/min)
    XY_FEEDRATE = 1200
    XY_FEEDRATE_SLOW = 300
    XY_FEEDRATE_TRAJ = 600      # 轨迹绘制默认速度
    Z_FEEDRATE = 200
    Z_FEEDRATE_FAST = 400
    Z_FEEDRATE_JOG = 100        # 高度测量微调速度

    def __init__(self, port=None, baudrate=115200):
        self.ser = None
        self.port = port
        self.baudrate = baudrate
        self.current_pos = {'X': 0, 'Y': 0, 'Z': 0, 'E0': 0}
        self.last_response = ""

        # v2.0 新增：轨迹系统
        self.trajectory_points = []     # 已加载的轨迹点列表 [(x,y), ...]
        self.trajectory_name = ""       # 轨迹名称
        self.trajectory_loaded = False

        # v2.0 新增：高度测量
        self.measured_z_platform = None # 平台表面Z坐标
        self.measured_z_block = None    # 样品块顶部Z坐标
        self.measured_height = None     # 计算出的样品块高度

    # ================== 连接与基础通信 ==================

    @staticmethod
    def list_ports():
        """列出所有可用串口"""
        ports = serial.tools.list_ports.comports()
        for p in ports:
            print(f"  {p.device} - {p.description}")
        return ports

    def connect(self):
        """自动查找并连接到Robin Nano"""
        if self.port:
            self._open_port(self.port)
            return

        ports = list(serial.tools.list_ports.comports())
        # 优先找 CH340
        for p in ports:
            if 'CH340' in p.description:
                try:
                    self._open_port(p.device)
                    print(f"[OK] 自动连接到 {p.device} (CH340)")
                    return
                except:
                    continue

        # 备选：其他 USB 串口
        for p in ports:
            if 'USB' in p.description or 'Serial' in p.description:
                try:
                    self._open_port(p.device)
                    print(f"[OK] 自动连接到 {p.device}")
                    return
                except:
                    continue

        # 逐个尝试（跳过蓝牙）
        for p in ports:
            if '蓝牙' in p.description or 'Bluetooth' in p.description:
                continue
            try:
                self._open_port(p.device)
                print(f"[!] 尝试连接 {p.device}")
                return
            except:
                pass

        print("[X] 未找到可用串口！")
        print("    请检查：1)USB线已连接 2)板子已上电 3)CH340驱动已安装")
        sys.exit(1)

    def _open_port(self, port):
        self.ser = serial.Serial(port, self.baudrate, timeout=3)
        time.sleep(3)  # 等待板子初始化
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        # 测试通信
        self.send_cmd_raw("M115", wait_response=True, timeout=3)
        resp = self.last_response.strip() if self.last_response else '无响应'
        if 'FIRMWARE' in resp or 'Marlin' in resp or 'Robin' in resp or 'ok' in resp.lower():
            print(f"    固件: {resp[:80]}")
        else:
            print(f"    响应: {resp[:80]}")

    def send_cmd_raw(self, cmd, wait_response=True, timeout=3):
        """发送原始G-code并等待响应"""
        if not self.ser or not self.ser.is_open:
            print("[X] 串口未连接")
            return None

        full_cmd = cmd.strip() + '\n'
        self.ser.write(full_cmd.encode())
        self.ser.flush()

        if wait_response:
            response = self._read_response(timeout)
            self.last_response = response
            return response
        return None

    def _read_response(self, timeout=3):
        """读取板子返回的响应"""
        response = ""
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.ser.in_waiting:
                line = self.ser.readline().decode('utf-8', errors='ignore')
                response += line
                if 'ok' in line.lower() or 'error' in line.lower():
                    break
            else:
                time.sleep(0.01)
        return response

    def send_cmd(self, cmd):
        """发送G-code（不等ok，快速发送）"""
        if self.ser and self.ser.is_open:
            self.ser.write((cmd.strip() + '\n').encode())
            self.ser.flush()
            time.sleep(0.005)  # 极短间隔，防止缓冲区溢出

    def wait_ok(self):
        """等待所有运动完成"""
        self.send_cmd_raw("M400")

    # ================== 初始化配置 ==================

    def configure(self):
        """配置机器参数"""
        print("\n>> 配置参数...")

        cmds = [
            f"M92 X{self.STEPS_PER_MM_XY:.1f} Y{self.STEPS_PER_MM_XY:.1f}",
            f"M92 Z{self.STEPS_PER_MM_Z:.1f}",
            f"M92 E{self.STEPS_PER_MM_Z:.1f}",
            "M211 S0",     # 取消软件限位
            "M302 S0",     # 允许冷挤出
            "M201 X300 Y300 Z50 E50",   # 加速度
            "M203 X50 Y50 Z10 E10",     # 最大速度
            "G91",
            "G92 X0 Y0 Z0 E0",
            "G90",
            "M500",        # 保存到EEPROM
        ]

        for cmd in cmds:
            resp = self.send_cmd_raw(cmd, timeout=1)
            if resp and 'error' in resp.lower():
                print(f"  [!] {cmd} -> {resp.strip()}")

        print(f"    X/Y: {self.STEPS_PER_MM_XY:.1f} step/mm (GT2同步带)")
        print(f"    Z:   {self.STEPS_PER_MM_Z:.1f} step/mm (丝杆4mm)")
        print(f"    E0:  {self.STEPS_PER_MM_Z:.1f} step/mm (打印平台丝杆4mm)")
        print(f"    限位:已禁用 | 冷挤出保护:已禁用")
        self.current_pos = {'X': 0, 'Y': 0, 'Z': 0, 'E0': 0}

    # ================== 基础运动 ==================

    def move_xy(self, x, y, feedrate=None):
        """移动喷嘴XY到绝对坐标"""
        if feedrate is None:
            feedrate = self.XY_FEEDRATE
        self.send_cmd(f"G1 X{x:.2f} Y{y:.2f} F{feedrate}")
        self.wait_ok()
        self.current_pos['X'] = x
        self.current_pos['Y'] = y

    def move_xy_relative(self, dx, dy, feedrate=None):
        """相对移动喷嘴XY"""
        if feedrate is None:
            feedrate = self.XY_FEEDRATE_SLOW
        self.send_cmd("G91")
        self.send_cmd(f"G1 X{dx:.2f} Y{dy:.2f} F{feedrate}")
        self.send_cmd("G90")
        self.wait_ok()
        self.current_pos['X'] += dx
        self.current_pos['Y'] += dy

    def move_z_nozzle_platform(self, z, feedrate=None):
        """移动喷嘴平台Z轴到绝对坐标"""
        if feedrate is None:
            feedrate = self.Z_FEEDRATE
        self.send_cmd(f"G1 Z{z:.2f} F{feedrate}")
        self.wait_ok()
        self.current_pos['Z'] = z

    def move_z_print_platform(self, z, feedrate=None):
        """移动打印平台Z轴(E0)到绝对坐标"""
        if feedrate is None:
            feedrate = self.Z_FEEDRATE
        delta = z - self.current_pos.get('E0', 0)
        if abs(delta) < 0.001:
            return
        self.send_cmd("M83")  # 相对挤出模式
        self.send_cmd(f"G1 E{delta:.2f} F{feedrate}")
        self.wait_ok()
        self.current_pos['E0'] = z

    def move_z_nozzle_relative(self, dz, feedrate=None):
        """相对移动喷嘴平台Z"""
        if feedrate is None:
            feedrate = self.Z_FEEDRATE
        self.send_cmd("G91")
        self.send_cmd(f"G1 Z{dz:.2f} F{feedrate}")
        self.send_cmd("G90")
        self.wait_ok()
        self.current_pos['Z'] += dz

    def move_z_print_relative(self, dz, feedrate=None):
        """相对移动打印平台Z(E0)"""
        if feedrate is None:
            feedrate = self.Z_FEEDRATE
        self.send_cmd("M83")
        self.send_cmd(f"G1 E{dz:.2f} F{feedrate}")
        self.wait_ok()
        self.current_pos['E0'] += dz

    def disable_motors(self):
        """释放所有电机"""
        self.send_cmd("M18")
        print("  [电机释放] 可手动移动")

    def enable_motors(self):
        """锁定所有电机"""
        self.send_cmd("M17")

    def emergency_stop(self):
        """急停"""
        self.send_cmd("M112")
        print("  [急停!!]")

    def set_zero(self):
        """将当前位置设为坐标原点"""
        self.send_cmd("G92 X0 Y0 Z0 E0")
        self.current_pos = {'X': 0, 'Y': 0, 'Z': 0, 'E0': 0}
        print("  [零点] 当前位置已设为原点 (0,0,0,0)")

    def jog(self, axis, distance, feedrate=None):
        """微调某个轴"""
        axis_upper = axis.upper()
        if axis_upper in ('X', 'Y'):
            self.move_xy_relative(
                distance if axis_upper == 'X' else 0,
                distance if axis_upper == 'Y' else 0,
                feedrate or self.XY_FEEDRATE_SLOW
            )
        elif axis_upper == 'Z':
            self.move_z_nozzle_relative(distance, feedrate or self.Z_FEEDRATE_JOG)
        elif axis_upper in ('E', 'E0'):
            self.move_z_print_relative(distance, feedrate or self.Z_FEEDRATE_JOG)
        else:
            print(f"  [X] 未知轴: {axis}")

    # ================================================================
    # v2.0 新增：轨迹系统
    # ================================================================

    def load_trajectory(self, filepath):
        """
        从文件加载轨迹点。
        文件格式：每行 "X,Y"，# 开头为注释。
        坐标是相对于执行起点的偏移量。
        返回: (success, point_count, error_message)
        """
        if not os.path.exists(filepath):
            return False, 0, f"文件不存在: {filepath}"

        points = []
        try:
            with open(filepath, 'r', encoding='utf-8') as f:
                for line_num, line in enumerate(f, 1):
                    line = line.strip()
                    # 跳过空行和注释
                    if not line or line.startswith('#'):
                        continue
                    # 解析 "X,Y" 格式
                    parts = line.split(',')
                    if len(parts) != 2:
                        print(f"  [!] 第{line_num}行格式错误(已跳过): {line}")
                        continue
                    x = float(parts[0].strip())
                    y = float(parts[1].strip())
                    points.append((x, y))
        except Exception as e:
            return False, 0, f"读取文件出错: {e}"

        if len(points) < 2:
            return False, 0, "轨迹至少需要2个点"

        self.trajectory_points = points
        self.trajectory_name = os.path.basename(filepath)
        self.trajectory_loaded = True

        # 检查是否有斜线（评分要求只有水平/垂直移动）
        diagonal_warnings = []
        for i in range(1, len(points)):
            dx = abs(points[i][0] - points[i-1][0])
            dy = abs(points[i][1] - points[i-1][1])
            if dx > 0.01 and dy > 0.01:
                diagonal_warnings.append(
                    f"  第{i}段: ({points[i-1][0]:.1f},{points[i-1][1]:.1f})"
                    f" -> ({points[i][0]:.1f},{points[i][1]:.1f}) 不是水平/垂直线段!"
                )

        if diagonal_warnings:
            print(f"  [!] 警告：检测到非水平/垂直移动（斜线）：")
            for w in diagonal_warnings:
                print(w)
            print(f"  [!] 评分标准要求仅水平/垂直移动，请检查轨迹文件")

        return True, len(points), ""

    def set_trajectory(self, points, name="手动设置"):
        """
        直接设置轨迹点（不从文件加载）。
        points: [(x1,y1), (x2,y2), ...] 相对坐标列表
        """
        if len(points) < 2:
            print("  [X] 轨迹至少需要2个点")
            return False
        self.trajectory_points = list(points)
        self.trajectory_name = name
        self.trajectory_loaded = True
        return True

    def estimate_trajectory_time(self, feedrate=None):
        """
        估算轨迹执行时间（秒）。
        仅计算XY移动时间，不含Z轴移动。
        """
        if not self.trajectory_points:
            return 0

        if feedrate is None:
            feedrate = self.XY_FEEDRATE_TRAJ

        total_distance = 0
        for i in range(1, len(self.trajectory_points)):
            dx = self.trajectory_points[i][0] - self.trajectory_points[i-1][0]
            dy = self.trajectory_points[i][1] - self.trajectory_points[i-1][1]
            total_distance += math.sqrt(dx*dx + dy*dy)

        # 时间 = 距离 / 速度
        time_minutes = total_distance / feedrate
        return time_minutes * 60  # 转为秒

    def run_trajectory(self, z_height, feedrate=None, dry_run=False):
        """
        执行已加载的轨迹（v2.0核心功能）。

        工作方式：
        1. 记录当前喷嘴XY位置作为轨迹起点(原点)
        2. 将所有轨迹点的相对坐标加上起点偏移，转为绝对坐标
        3. 先降Z到绘制高度
        4. 逐条发送G1指令（每条等ok确认接收，不等运动完成）
           → Marlin自动排队(最多16条)，运动连续流畅
        5. 发送M400等待全部运动完成
        6. 计时：从第一条G1发出开始，到M400返回停止

        参数:
          z_height: 绘制时的喷嘴平台Z高度(mm) — 会先移动Z到此高度
          feedrate: XY移动速度(mm/min)，默认600
          dry_run: True=仅模拟不实际运动（测试用）

        返回:
          (success, elapsed_seconds, error_message)
        """
        if not self.trajectory_points:
            return False, 0, "没有加载轨迹！请先用 traj_load <文件> 加载"

        if feedrate is None:
            feedrate = self.XY_FEEDRATE_TRAJ

        # 1. 记录轨迹起点（喷嘴当前位置）
        origin_x = self.current_pos['X']
        origin_y = self.current_pos['Y']

        # 2. 计算绝对坐标
        abs_points = []
        for (rx, ry) in self.trajectory_points:
            abs_points.append((origin_x + rx, origin_y + ry))

        # 3. 显示轨迹信息
        n_points = len(abs_points)
        # 计算轨迹总距离
        total_dist = 0
        for i in range(1, n_points):
            dx = abs_points[i][0] - abs_points[i-1][0]
            dy = abs_points[i][1] - abs_points[i-1][1]
            total_dist += math.sqrt(dx*dx + dy*dy)
        est_time = total_dist / feedrate * 60

        # 计算轨迹边界
        xs = [p[0] for p in abs_points]
        ys = [p[1] for p in abs_points]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)

        print(f"\n{'='*50}")
        print(f"  轨迹执行")
        print(f"{'='*50}")
        print(f"  轨迹名称: {self.trajectory_name}")
        print(f"  点数: {n_points}  |  总距离: {total_dist:.1f} mm")
        print(f"  速度: {feedrate} mm/min  |  预计时间: {est_time:.1f} 秒")
        print(f"  范围: X[{min_x:.1f} ~ {max_x:.1f}]  Y[{min_y:.1f} ~ {max_y:.1f}]")
        print(f"  起点(喷嘴当前位置): X={origin_x:.2f} Y={origin_y:.2f}")
        print(f"  绘制Z高度: {z_height:.2f} mm")
        print(f"{'='*50}")

        # 检查是否在5分钟限制内
        if est_time > 270:  # 4.5分钟预留余量
            print(f"  [!] 警告：预计时间 {est_time:.0f}秒 接近5分钟限制！")
            print(f"       建议提高速度或减少轨迹点数")

        if dry_run:
            print(f"  [模拟模式] 未实际运动")
            return True, est_time, ""

        # 4. 【关键改进】逐条发送G1，每条等ok确认接收（不等运动完成）
        #    这样Marlin串口缓冲区不会溢出，planner队列保持满（最多16条）
        #    运动连续流畅，和"一次性输入"效果一样
        print(f"\n  降Z到绘制高度 {z_height:.2f} mm...")
        self.move_z_nozzle_platform(z_height, feedrate=self.Z_FEEDRATE)

        print(f"  发送轨迹指令 ({n_points} 条)...")
        print(f"  [计时开始] 喷嘴开始运动...")

        # 逐条发送，每条等ok（约5-10ms），不等运动完成
        # Marlin自动排队，运动连续无停顿
        for i, (x, y) in enumerate(abs_points):
            if i == 0:
                # 第一条G1：开始计时
                t_start = time.time()
                self.send_cmd_raw(f"G1 X{x:.2f} Y{y:.2f} F{feedrate}", timeout=3)
            else:
                self.send_cmd_raw(f"G1 X{x:.2f} Y{y:.2f} F{feedrate}", timeout=1)

        # n_points 条指令全部已进入Marlin队列
        # 发送M400等待全部运动完成
        print(f"  等待运动完成...")
        self.send_cmd_raw("M400", wait_response=True, timeout=300)

        t_end = time.time()
        elapsed = t_end - t_start

        # 5. 更新当前位置（轨迹最后一个点）
        self.current_pos['X'] = abs_points[-1][0]
        self.current_pos['Y'] = abs_points[-1][1]

        # 6. 输出结果
        print(f"\n  {'='*40}")
        print(f"  [OK] 轨迹绘制完成！")
        print(f"  执行时间: {elapsed:.1f} 秒 ({elapsed/60:.2f} 分钟)")
        if elapsed < 300:
            print(f"  剩余时间: {300 - elapsed:.0f} 秒 (5分钟限制内)")
        else:
            print(f"  [!] 超出5分钟限制！")
        print(f"  终点位置: X={abs_points[-1][0]:.2f} Y={abs_points[-1][1]:.2f}")
        print(f"  {'='*40}")

        return True, elapsed, ""

    def show_trajectory(self):
        """显示已加载的轨迹信息"""
        if not self.trajectory_points:
            print("  (未加载轨迹)")
            return

        print(f"\n  轨迹: {self.trajectory_name}")
        print(f"  点数: {len(self.trajectory_points)}")
        # 计算边界
        xs = [p[0] for p in self.trajectory_points]
        ys = [p[1] for p in self.trajectory_points]
        print(f"  范围(相对): X[{min(xs):.1f} ~ {max(xs):.1f}]  Y[{min(ys):.1f} ~ {max(ys):.1f}]")
        print(f"  点列表(相对坐标):")
        for i, (x, y) in enumerate(self.trajectory_points):
            marker = " <-- 起点" if i == 0 else (" <-- 终点" if i == len(self.trajectory_points)-1 else "")
            print(f"    {i:2d}: ({x:7.2f}, {y:7.2f}){marker}")

    # ================================================================
    # v2.0 新增：高度测量向导
    # ================================================================

    def measure_height_wizard(self):
        """
        引导式高度测量。

        步骤:
          1. 将打印平台升/降到方便操作的位置
          2. 缓慢降低喷嘴平台Z，直到笔尖恰好触碰平台表面 → 记录 Z_platform
          3. 将样品块放在平台上
          4. 缓慢降低喷嘴平台Z，直到笔尖恰好触碰样品块顶部 → 记录 Z_block
          5. 自动计算: 样品块高度 = Z_block - Z_platform

        注意：此方法测量的是喷嘴平台Z的相对变化，
              前提是打印平台Z保持不动。
        """
        print(f"\n{'='*60}")
        print(f"  样品块高度测量向导")
        print(f"{'='*60}")
        print(f"")
        print(f"  原理：分别测量笔尖触碰平台和触碰块顶时的Z坐标，")
        print(f"        两者之差即为样品块高度。")
        print(f"")
        print(f"  前提：打印平台Z轴在整个测量过程中保持不变！")
        print(f"        喷嘴平台Z轴用于上下移动喷嘴。")
        print(f"")

        # --- 步骤1：测量平台表面 ---
        print(f"  --- 步骤1：测量平台表面高度 ---")
        print(f"  请确保样品块未放在平台上。")
        input(f"  按回车继续...")

        print(f"")
        print(f"  现在请用微调命令(jog)缓慢降低喷嘴，")
        print(f"  直到笔尖恰好触碰平台表面。")
        print(f"")
        print(f"  建议微调步长：")
        print(f"    粗调: m z -2   (每次降2mm)")
        print(f"    中调: m z -0.5 (每次降0.5mm)")
        print(f"    精调: m z -0.1 (每次降0.1mm)")
        print(f"")
        print(f"  当笔尖触碰平台表面后，输入 save_platform 记录当前位置。")
        print(f"  输入 cancel 取消测量。")
        print(f"")

        while True:
            cmd = input("  [测量-步骤1] >>> ").strip().lower()
            if cmd == 'save_platform':
                self.measured_z_platform = self.current_pos['Z']
                print(f"  [OK] 平台表面Z坐标已记录: Z_platform = {self.measured_z_platform:.3f} mm")
                break
            elif cmd == 'cancel':
                print("  [取消] 高度测量已取消")
                return False
            elif cmd.startswith('m '):
                # 在测量过程中允许微调
                parts = cmd.split()
                if len(parts) >= 3:
                    axis, d = parts[1].upper(), float(parts[2])
                    self.jog(axis, d)
                    print(f"    当前位置: Z={self.current_pos['Z']:.3f} mm")
            elif cmd == 'pos':
                print(f"    当前位置: X={self.current_pos['X']:.2f} Y={self.current_pos['Y']:.2f} "
                      f"喷嘴Z={self.current_pos['Z']:.3f} 平台Z(E0)={self.current_pos['E0']:.3f}")
            elif cmd == 'help':
                print("  m z <距离> = 微调 | pos = 查看位置 | save_platform = 记录 | cancel = 取消")
            else:
                print(f"  未知命令: {cmd} (输入 help 查看可用命令)")

        # --- 步骤2：测量样品块顶部 ---
        print(f"\n  --- 步骤2：测量样品块顶部高度 ---")
        print(f"  请将样品块放在打印平台上（不要移动平台Z轴！）。")
        print(f"  [注意] 此时喷嘴在平台表面高度，放上块后喷嘴在块顶面下方。")
        print(f"         请先用 m z 2 抬升喷嘴，再缓慢降低触碰块顶。")
        input(f"  放好后按回车继续...")

        print(f"")
        print(f"  现在请用微调命令调整喷嘴高度，")
        print(f"  直到笔尖恰好触碰样品块顶部表面。")
        print(f"")
        print(f"  建议：先 m z 2 抬升，再逐步降低：")
        print(f"    m z -0.5  (每次降0.5mm)")
        print(f"    m z -0.1  (每次降0.1mm，最后逼近用)")
        print(f"")

        while True:
            cmd = input("  [测量-步骤2] >>> ").strip().lower()
            if cmd == 'save_block':
                self.measured_z_block = self.current_pos['Z']
                print(f"  [OK] 样品块顶部Z坐标已记录: Z_block = {self.measured_z_block:.3f} mm")
                break
            elif cmd == 'cancel':
                print("  [取消] 高度测量已取消")
                return False
            elif cmd.startswith('m '):
                parts = cmd.split()
                if len(parts) >= 3:
                    axis, d = parts[1].upper(), float(parts[2])
                    self.jog(axis, d)
                    print(f"    当前位置: Z={self.current_pos['Z']:.3f} mm")
            elif cmd == 'pos':
                print(f"    当前位置: X={self.current_pos['X']:.2f} Y={self.current_pos['Y']:.2f} "
                      f"喷嘴Z={self.current_pos['Z']:.3f} 平台Z(E0)={self.current_pos['E0']:.3f}")
            elif cmd == 'help':
                print("  m z <距离> = 微调 | pos = 查看位置 | save_block = 记录 | cancel = 取消")
            else:
                print(f"  未知命令: {cmd} (输入 help 查看可用命令)")

        # --- 步骤3：计算高度 ---
        # 样品块高度 = 两次测量的Z坐标差的绝对值
        self.measured_height = abs(self.measured_z_block - self.measured_z_platform)

        print(f"\n  {'='*40}")
        print(f"  [测量完成]")
        print(f"  平台表面 Z = {self.measured_z_platform:.3f} mm")
        print(f"  样品块顶 Z = {self.measured_z_block:.3f} mm")
        print(f"  样品块高度  = {self.measured_height:.3f} mm")
        print(f"  {'='*40}")

        return True

    # ================================================================
    # v2.0 新增：完整任务流程
    # ================================================================

    def run_full_task(self, target_x, target_y, target_z, trajectory_file, traj_feedrate=None):
        """
        执行完整任务流程（一键式）。

        流程:
          1. 高度测量向导
          2. 喷嘴定位到指定(x,y,z)
          3. 移开样品块
          4. 定位验证（笔尖在指定z坐标）
          5. 放回样品块
          6. 在样品块顶部绘制轨迹
          7. 报告总时间

        参数:
          target_x, target_y, target_z: 目标坐标
          trajectory_file: 轨迹文件路径
          traj_feedrate: 轨迹绘制速度
        """
        print(f"\n{'='*60}")
        print(f"  完整任务流程")
        print(f"{'='*60}")
        print(f"  目标坐标: X={target_x:.2f} Y={target_y:.2f} Z={target_z:.2f}")
        print(f"  轨迹文件: {trajectory_file}")
        print(f"")

        task_start = time.time()

        # Step 1: 高度测量
        print(f"\n  >>> 阶段1/4: 高度测量 <<<")
        if not self.measure_height_wizard():
            print("[X] 任务中止：高度测量未完成")
            return False

        # Step 2: 定位
        print(f"\n  >>> 阶段2/4: 定位到目标坐标 <<<")
        print(f"  移开样品块，准备定位...")
        input(f"  移开后按回车继续...")

        print(f"  正在移动到目标坐标 ({target_x:.2f}, {target_y:.2f}, {target_z:.2f})...")
        self.move_xy(target_x, target_y)
        self.move_z_nozzle_platform(target_z)
        print(f"  [OK] 定位完成")
        print(f"  请验证笔尖是否在指定位置。")

        # Step 3: 准备绘制
        print(f"\n  >>> 阶段3/4: 准备轨迹绘制 <<<")
        print(f"  请放回样品块，在块顶放好纸张。")

        # 加载轨迹
        ok, n_pts, err = self.load_trajectory(trajectory_file)
        if not ok:
            print(f"  [X] 轨迹加载失败: {err}")
            return False
        print(f"  轨迹已加载: {self.trajectory_name} ({n_pts} 个点)")

        input(f"  准备好后按回车开始绘制...")

        # Step 4: 绘制轨迹
        print(f"\n  >>> 阶段4/4: 绘制轨迹 <<<")

        # 计算绘制高度：Z_block（块顶对应的喷嘴平台Z坐标）
        draw_z = self.measured_z_block
        print(f"  绘制Z高度: {draw_z:.3f} mm (样品块顶部)")

        # 执行轨迹前：先将Z抬到安全高度，避免移动到起点时撞到样品块
        # （run_trajectory 内部会自动降Z到绘制高度、执行XY轨迹、计时）
        safe_z = draw_z + 5.0  # 抬高5mm
        self.move_z_nozzle_platform(safe_z, feedrate=self.Z_FEEDRATE_FAST)
        print(f"  Z已抬到安全高度 {safe_z:.2f} mm，准备绘制...")

        # 执行轨迹
        ok, elapsed, err = self.run_trajectory(draw_z, feedrate=traj_feedrate)
        if not ok:
            print(f"  [X] 轨迹执行失败: {err}")
            return False

        task_end = time.time()
        total_time = task_end - task_start

        # 最终报告
        print(f"\n{'='*60}")
        print(f"  任务完成报告")
        print(f"{'='*60}")
        print(f"  目标坐标: ({target_x:.2f}, {target_y:.2f}, {target_z:.2f})")
        print(f"  样品块高度: {self.measured_height:.3f} mm")
        print(f"  轨迹: {self.trajectory_name} ({len(self.trajectory_points)}点)")
        print(f"  轨迹执行时间: {elapsed:.1f} 秒")
        print(f"  总操作时间: {total_time:.0f} 秒 ({total_time/60:.2f} 分钟)")
        if total_time < 300:
            print(f"  [OK] 在5分钟限制内完成！剩余 {300-total_time:.0f} 秒")
        else:
            print(f"  [!] 超出5分钟限制 ({total_time-300:.0f} 秒)")
        print(f"{'='*60}")

        return True

    # ================== 关闭 ==================

    def close(self):
        """关闭串口连接"""
        if self.ser and self.ser.is_open:
            self.disable_motors()
            self.ser.close()
            print("\n  连接已关闭")


# ================================================================
# 交互式控制台
# ================================================================

def interactive_console(nano: RobinNano):
    """交互式控制界面"""
    print(r"""
╔══════════════════════════════════════════════════════╗
║     空间定位机构 — 交互控制台  v2.0                   ║
║     MKS Robin Nano + TMC2209                         ║
╚══════════════════════════════════════════════════════╝

命令说明：
  === 基础运动 ===
  xy X Y       绝对移动喷嘴XY (mm)         例: xy 50 30
  zx Z         喷嘴平台Z轴移动到Z (mm)       例: zx 10
  zp Z         打印平台Z轴移动到Z (mm)       例: zp 5
  m axis d     微调某轴 d mm                 例: m x 0.5  /  m z -1
  home         将当前位置设为坐标原点
  pos          显示当前位置
  free         释放所有电机（手动操作时用）

  === 轨迹系统 [v2.0新功能] ===
  traj_load <文件>  从文件加载轨迹           例: traj_load trajectories/square_30x30.txt
  traj_show         显示已加载的轨迹
  traj_run <Z> [F]  执行轨迹(Z=绘制高度,F=速度) 例: traj_run 15.5 600
  traj_time [F]     估算轨迹执行时间          例: traj_time 600
  traj_dry <Z> [F]  模拟执行(不实际运动)     例: traj_dry 15 600

  === 内置预设轨迹 [v2.0新功能] ===
  traj_square <边长>           正方形轨迹     例: traj_square 30
  traj_zigzag <宽> <高> <段数> 之字形轨迹     例: traj_zigzag 40 30 5
  traj_cross <宽> <高>         十字形轨迹     例: traj_cross 40 40

  === 高度测量 [v2.0新功能] ===
  measure       启动高度测量向导

  === 完整任务 [v2.0新功能] ===
  task <X> <Y> <Z> <轨迹文件> [F]  一键执行完整任务流程
    例: task 30 30 20 trajectories/square_30x30.txt 600

  === 其他 ===
  raw GCODE     直接发送G-code（调试用）
  stop          急停
  exit          退出程序
  help          显示此帮助

轴名: X=喷嘴X, Y=喷嘴Y, Z=喷嘴平台Z, E0=打印平台Z
""")

    while True:
        try:
            cmd = input("\n>>> ").strip()
            if not cmd:
                continue

            parts = cmd.split()
            cmd_lower = cmd.lower()
            parts_lower = cmd_lower.split()

            # ========== 基础命令 ==========

            if parts_lower[0] == 'exit':
                break

            elif parts_lower[0] == 'help':
                print("基础: xy X Y | zx Z | zp Z | m axis d | home | pos | free")
                print("轨迹: traj_load <文件> | traj_show | traj_run <Z> [F] | traj_time [F] | traj_dry <Z> [F]")
                print("预设: traj_square <边> | traj_zigzag <W> <H> <N> | traj_cross <W> <H>")
                print("测量: measure")
                print("任务: task <X> <Y> <Z> <轨迹文件> [F]")
                print("其他: raw GCODE | stop | exit")

            elif parts_lower[0] == 'xy':
                if len(parts) >= 3:
                    x, y = float(parts[1]), float(parts[2])
                    nano.move_xy(x, y)
                else:
                    print("用法: xy <X坐标> <Y坐标>  例: xy 50 30")

            elif parts_lower[0] == 'zx':
                if len(parts) >= 2:
                    nano.move_z_nozzle_platform(float(parts[1]))
                else:
                    print("用法: zx <Z坐标>  例: zx 10")

            elif parts_lower[0] == 'zp':
                if len(parts) >= 2:
                    nano.move_z_print_platform(float(parts[1]))
                else:
                    print("用法: zp <Z坐标>  例: zp 5")

            elif parts_lower[0] == 'm':
                if len(parts) >= 3:
                    axis, d = parts[1].upper(), float(parts[2])
                    nano.jog(axis, d)
                    print(f"  当前位置: X={nano.current_pos['X']:.2f} Y={nano.current_pos['Y']:.2f} "
                          f"喷嘴Z={nano.current_pos['Z']:.3f} 平台Z(E0)={nano.current_pos['E0']:.3f}")
                else:
                    print("用法: m <轴> <距离mm>  例: m x 0.5, m z -1")

            elif parts_lower[0] == 'home':
                nano.set_zero()

            elif parts_lower[0] == 'pos':
                print(f"  喷嘴 X={nano.current_pos['X']:.2f} Y={nano.current_pos['Y']:.2f}  "
                      f"喷嘴平台Z={nano.current_pos['Z']:.3f}  打印平台Z(E0)={nano.current_pos['E0']:.3f}")
                if nano.measured_height is not None:
                    print(f"  [测量记录] 平台Z={nano.measured_z_platform:.3f}  "
                          f"块顶Z={nano.measured_z_block:.3f}  高度={nano.measured_height:.3f}")

            elif parts_lower[0] == 'free':
                nano.disable_motors()

            elif parts_lower[0] == 'stop':
                nano.emergency_stop()

            # ========== 轨迹系统 ==========

            elif parts_lower[0] == 'traj_load':
                if len(parts) >= 2:
                    filepath = parts[1]
                    # 支持相对路径（相对于脚本目录）
                    if not os.path.isabs(filepath):
                        script_dir = os.path.dirname(os.path.abspath(__file__))
                        filepath = os.path.join(script_dir, filepath)
                    ok, n_pts, err = nano.load_trajectory(filepath)
                    if ok:
                        print(f"  [OK] 已加载轨迹: {nano.trajectory_name} ({n_pts} 个点)")
                        nano.show_trajectory()
                    else:
                        print(f"  [X] 加载失败: {err}")
                else:
                    print("用法: traj_load <文件路径>  例: traj_load trajectories/square_30x30.txt")

            elif parts_lower[0] == 'traj_show':
                nano.show_trajectory()

            elif parts_lower[0] == 'traj_run':
                if len(parts) >= 2:
                    z_height = float(parts[1])
                    feedrate = float(parts[2]) if len(parts) >= 3 else None
                    ok, elapsed, err = nano.run_trajectory(z_height, feedrate)
                    if ok:
                        print(f"  [OK] 轨迹执行完成，耗时 {elapsed:.1f} 秒")
                    else:
                        print(f"  [X] 执行失败: {err}")
                else:
                    print("用法: traj_run <Z高度> [速度]  例: traj_run 15 600")

            elif parts_lower[0] == 'traj_dry':
                if len(parts) >= 2:
                    z_height = float(parts[1])
                    feedrate = float(parts[2]) if len(parts) >= 3 else None
                    ok, elapsed, err = nano.run_trajectory(z_height, feedrate, dry_run=True)
                    if ok:
                        print(f"  [模拟完成] 预计耗时 {elapsed:.1f} 秒")
                    else:
                        print(f"  [X] 模拟失败: {err}")
                else:
                    print("用法: traj_dry <Z高度> [速度]  例: traj_dry 15 600")

            elif parts_lower[0] == 'traj_time':
                feedrate = float(parts[1]) if len(parts) >= 2 else None
                t = nano.estimate_trajectory_time(feedrate)
                print(f"  预计轨迹执行时间: {t:.1f} 秒 ({t/60:.2f} 分钟)")
                if t > 270:
                    print(f"  [!] 接近5分钟限制，建议提高速度或减少点数")

            # ========== 内置预设轨迹 ==========

            elif parts_lower[0] == 'traj_square':
                if len(parts) >= 2:
                    side = float(parts[1])
                    points = [
                        (0, 0), (side, 0), (side, side), (0, side), (0, 0)
                    ]
                    nano.set_trajectory(points, f"正方形_{side}x{side}mm")
                    print(f"  [OK] 已设置正方形轨迹: {side}×{side}mm ({len(points)}点)")
                    nano.show_trajectory()
                else:
                    print("用法: traj_square <边长mm>  例: traj_square 30")

            elif parts_lower[0] == 'traj_zigzag':
                if len(parts) >= 4:
                    w, h, n = float(parts[1]), float(parts[2]), int(parts[3])
                    if n < 2:
                        print("段数至少为2")
                    else:
                        points = []
                        seg_h = h / n
                        for i in range(n + 1):
                            y = i * seg_h
                            x = w if (i % 2 == 1) else 0
                            points.append((x, y))
                        nano.set_trajectory(points, f"之字_{w}x{h}mm_{n}段")
                        print(f"  [OK] 已设置之字形轨迹: {w}×{h}mm, {n}段 ({len(points)}点)")
                        nano.show_trajectory()
                else:
                    print("用法: traj_zigzag <宽> <高> <段数>  例: traj_zigzag 40 30 5")

            elif parts_lower[0] == 'traj_cross':
                if len(parts) >= 3:
                    w, h = float(parts[1]), float(parts[2])
                    hw, hh = w/2, h/2
                    points = [
                        (0, hh),        # 左端
                        (w, hh),        # 右端
                        (hw, hh),       # 回到中心
                        (hw, 0),        # 下端
                        (hw, h),        # 上端
                        (hw, hh),       # 回到中心
                    ]
                    nano.set_trajectory(points, f"十字_{w}x{h}mm")
                    print(f"  [OK] 已设置十字形轨迹: {w}×{h}mm ({len(points)}点)")
                    nano.show_trajectory()
                else:
                    print("用法: traj_cross <宽> <高>  例: traj_cross 40 40")

            # ========== 高度测量 ==========

            elif parts_lower[0] == 'measure':
                nano.measure_height_wizard()

            # ========== 完整任务 ==========

            elif parts_lower[0] == 'task':
                if len(parts) >= 5:
                    tx, ty, tz = float(parts[1]), float(parts[2]), float(parts[3])
                    traj_file = parts[4]
                    feedrate = float(parts[5]) if len(parts) >= 6 else None
                    # 处理相对路径
                    if not os.path.isabs(traj_file):
                        script_dir = os.path.dirname(os.path.abspath(__file__))
                        traj_file = os.path.join(script_dir, traj_file)
                    nano.run_full_task(tx, ty, tz, traj_file, feedrate)
                else:
                    print("用法: task <X> <Y> <Z> <轨迹文件> [速度]")
                    print("  例: task 30 30 20 trajectories/square_30x30.txt 600")

            # ========== 原始G-code ==========

            elif parts_lower[0] == 'raw':
                gcode = ' '.join(parts[1:])
                if gcode:
                    resp = nano.send_cmd_raw(gcode, timeout=3)
                    print(f"  <- {resp.strip() if resp else '无响应'}")
                else:
                    print("用法: raw <G-code>  例: raw M503")

            else:
                print(f"未知命令: {parts[0]}，输入 help 查看帮助")

        except KeyboardInterrupt:
            print("\n中断")
            break
        except ValueError as e:
            print(f"参数错误: {e}")
        except Exception as e:
            print(f"错误: {e}")


# ================================================================
# 主入口
# ================================================================

def main():
    print(r"""
╔══════════════════════════════════════════════════╗
║  MKS Robin Nano — 空间定位机构控制程序 v2.0      ║
║  ==============================================  ║
║  XY: GT2同步带, 20齿 → 80 step/mm               ║
║  Z:  滚珠丝杆, 导程4mm → 800 step/mm             ║
║  微步: 16微步 (MS1=1, MS2=0)                     ║
║  新增: 轨迹预编程 | 批量执行 | 计时 | 高度测量    ║
╚══════════════════════════════════════════════════╝
""")

    # 1. 列出串口
    print("[1/3] 扫描可用串口...")
    ports = RobinNano.list_ports()
    if not ports:
        print("      (没有找到串口，请检查连接)")
        choice = input("\n手动输入COM口 (如COM3) 或按回车退出: ").strip()
        if choice:
            nano = RobinNano(port=choice)
            nano.connect()
        else:
            return
    else:
        print("\n自动连接中...")
        nano = RobinNano()
        nano.connect()

    # 2. 配置参数
    print("\n[2/3] 初始化参数...")
    nano.configure()

    # 3. 确认零点
    print(f"\n[3/3] 准备就绪！")
    print(f"  请将平台移动到机械原点位置，然后执行 home 命令设为零点。")
    print(f"  输入 measure 启动高度测量向导。")
    print(f"  输入 task 执行完整任务流程。")

    # 4. 进入交互控制
    interactive_console(nano)

    # 5. 关闭
    nano.close()


if __name__ == '__main__':
    main()
