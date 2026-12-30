#!/usr/bin/env python3
"""Reusable raw-encoder / RViz direction comparison for hardware 2."""
import math
from pathlib import Path
import sys
import tkinter as tk
from tkinter import messagebox
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import yaml

# Source tree and installed ROS executable layouts.
calibration_dir = Path(__file__).resolve().parents[3] / 'hardware'
if not (calibration_dir / 'calibrate.py').is_file():
    from ament_index_python.packages import get_package_prefix
    calibration_dir = Path(get_package_prefix('shift_ostrich')) / 'lib/shift_ostrich'
sys.path.insert(0, str(calibration_dir))
from calibrate import Bus, enable_hold


class DirectionTest:
    def __init__(self, root, node):
        self.root, self.node = root, node
        node.declare_parameter('config_path', '')
        self.path = Path(node.get_parameter('config_path').value).resolve()
        self.config = yaml.safe_load(self.path.read_text())
        self.motors = self.config['joints']
        if self.config.get('hardware_id') != 2 or sorted(m['id'] for m in self.motors) != list(range(1, 11)):
            raise ValueError('Expected hardware 2 configuration with IDs 1..10')
        self.bus = None
        self.enabled = set()
        self.baseline, self.targets, self.sent, self.bounds = {}, {}, {}, {}
        self.checked = set()
        self.variables, self.labels, self.scales = {}, {}, {}
        self.pub = node.create_publisher(JointState, '/joint_states', 10)
        root.title('2호기 · RViz / 실제 모터 방향 비교')
        tk.Label(root, text='슬라이더 +각도 = RViz URDF +회전 / 실제 엔코더 증가\n현재 자세 기준 ±90°, 최대 15°/s. 영점 보정 도구가 아닙니다.', justify='left').grid(row=0, column=0, columnspan=5, sticky='w')
        tk.Button(root, text='현재 자세 유지 · 토크 ON', command=self.hold).grid(row=2, column=0, columnspan=2, sticky='ew')
        tk.Button(root, text='토크 OFF', command=self.stop, bg='#f3b3b3').grid(row=2, column=2, sticky='ew')
        tk.Label(root, text='실물이 RViz와 같으면 +1 / 반대면 -1 저장').grid(row=2, column=3, columnspan=2)
        for row, motor in enumerate(self.motors, 3):
            mid = motor['id']
            tk.Label(root, text=f"ID {mid:2} {motor['joint_name']}", width=24, anchor='w').grid(row=row, column=0)
            var = tk.DoubleVar(value=0)
            scale = tk.Scale(root, variable=var, from_=-90, to=90, resolution=0.1, orient='horizontal', length=300, state='disabled')
            scale.grid(row=row, column=1)
            self.variables[mid], self.scales[mid] = var, scale
            label = tk.Label(root, text=self.saved_text(motor), width=20)
            label.grid(row=row, column=2)
            self.labels[mid] = label
            tk.Button(root, text='같음 (+1) 저장', command=lambda m=motor: self.save(m, 1)).grid(row=row, column=3)
            tk.Button(root, text='반대 (-1) 저장', command=lambda m=motor: self.save(m, -1)).grid(row=row, column=4)
        self.status = tk.StringVar(value='대기: 토크 ON 버튼을 누르기 전에는 모터에 연결하지 않습니다.')
        tk.Label(root, textvariable=self.status, wraplength=900, justify='left').grid(row=13, column=0, columnspan=5, sticky='w')
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.last_time = time.monotonic()
        root.after(50, self.update)

    @staticmethod
    def saved_text(motor):
        return f"저장 방향: {motor['direction']:+d}" if motor.get('direction_checked') and motor.get('direction') in (-1, 1) else '방향 미확인'

    def hold(self):
        if self.bus:
            return
        try:
            self.bus = Bus(self.config['bus']['device'], self.config['bus']['baudrate'])
            states = self.bus.inspect(self.motors)
            if len(states) != 10 or any(s['model'] != 1060 for s in states.values()):
                raise ValueError('All ten verified XL430 motors must respond')
            # Preflight, including local test travel, before enabling any motor.
            for m in self.motors:
                mid = m['id']
                low = max(int(m.get('min_position_tick', 0)), self.bus.read(mid, 52, 4))
                high = min(int(m.get('max_position_tick', 4095)), self.bus.read(mid, 48, 4))
                # Mode 3 torque enable resets a signed/multiturn encoder to one turn.
                tick = states[mid]['position'] % 4096
                if not low <= tick <= high:
                    raise ValueError(f'ID {mid}: 현재 위치 {tick} tick, 모터 설정 범위 {low}..{high} tick')
                if states[mid]['drive_mode'] & 4:
                    raise ValueError(f'ID {mid}: 시간 기반 프로파일 설정입니다. Drive Mode 확인이 필요합니다.')
                self.bounds[mid] = (low, high)
            enable_hold(self.bus, self.motors, states, self.enabled)
            for m in self.motors:
                mid = m['id']
                self.baseline[mid] = self.bus.read(mid, 132, 4) % 4096
                self.sent[mid] = float(self.baseline[mid])
                self.variables[mid].set(0)
                low, high = self.bounds[mid]
                self.scales[mid].configure(from_=max(-90, math.ceil((low-self.baseline[mid])*360/4096*10)/10),
                                           to=min(90, math.floor((high-self.baseline[mid])*360/4096*10)/10), state='normal')
            self.status.set('현재 자세 유지 중. 관절 하나씩 움직여 비교하세요. 방향 저장 후에도 시험 슬라이더는 항상 원시 엔코더 기준입니다.')
        except Exception as exc:
            self.stop()
            messagebox.showerror('시작 실패', str(exc))

    def save(self, motor, direction):
        mid = motor['id']
        if mid not in self.checked:
            messagebox.showinfo('먼저 움직임 확인', '토크 ON 후 해당 관절을 움직여 실물과 RViz 방향을 비교하세요.')
            return
        try:
            latest = yaml.safe_load(self.path.read_text())
            entry = next(m for m in latest['joints'] if m['id'] == mid and m['joint_name'] == motor['joint_name'])
            entry.update(direction=direction, direction_checked=True)
            temp = self.path.with_suffix('.yaml.tmp')
            temp.write_text(yaml.safe_dump(latest, sort_keys=False, allow_unicode=True))
            temp.replace(self.path)
            motor.update(direction=direction, direction_checked=True)
            self.labels[mid].configure(text=self.saved_text(motor))
            self.status.set(f'ID {mid} direction={direction:+d} 저장: {self.path}. 영점은 변경하지 않았습니다.')
        except Exception as exc:
            messagebox.showerror('저장 실패', str(exc))

    def update(self):
        try:
            now = time.monotonic()
            elapsed = min(0.1, now-self.last_time)
            self.last_time = now
            if self.bus:
                for motor in self.motors:
                    mid = motor['id']
                    offset = self.variables[mid].get()
                    target = self.baseline[mid] + offset*4096/360
                    low, high = self.bounds[mid]
                    target = max(low, min(high, target))
                    maximum = 15*4096/360*elapsed
                    self.sent[mid] += max(-maximum, min(maximum, target-self.sent[mid]))
                    tick = round(self.sent[mid])
                    previous = self.targets.get(mid, self.baseline[mid])
                    if tick != previous:
                        if self.bus.read(mid, 70, 1):
                            raise RuntimeError(f'ID {mid}: hardware error; stopping')
                        self.bus.write(mid, 116, 4, tick)
                        self.targets[mid] = tick
                    if abs(tick-self.baseline[mid]) >= 3:
                        self.checked.add(mid)
            msg = JointState()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            for motor in self.motors:
                mid = motor['id']
                msg.name.append(motor['joint_name'])
                # Display the streamed raw offset, deliberately ignoring saved direction.
                degrees = (self.sent[mid]-self.baseline[mid])*360/4096 if self.bus and mid in self.sent else 0
                msg.position.append(math.radians(degrees))
            self.pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0)
        except Exception as exc:
            self.stop()
            self.status.set(f'정지: {exc}')
        self.root.after(50, self.update)

    def stop(self):
        failures = []
        if self.bus:
            self.bus.port.is_using = False
            for mid in sorted(self.enabled):
                try:
                    self.bus.write(mid, 64, 1, 0)
                except Exception as exc:
                    failures.append(f'ID {mid}: {exc}')
                    self.bus.port.is_using = False
            self.bus.port.closePort()
            self.bus.lock.close()
        self.bus = None
        self.enabled.clear()
        self.targets.clear()
        for scale in self.scales.values():
            scale.configure(state='disabled')
        self.status.set('토크 OFF. 원위치로 자동 이동하지 않습니다.' if not failures else '토크 OFF 실패: '+'; '.join(failures))
        if failures:
            messagebox.showerror('토크 OFF 실패 · 전원 확인', '\n'.join(failures))

    def close(self):
        self.stop()
        self.root.destroy()


def main():
    rclpy.init()
    node = Node('hardware_2_direction_test')
    app = None
    try:
        root = tk.Tk()
        app = DirectionTest(root, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if app and app.bus:
            app.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
