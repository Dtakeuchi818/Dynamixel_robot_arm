"""URDFの質量・重心から重力補償電流を計算する（ROS非依存）。"""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from .exceptions import ConfigurationError, SafetyViolationError


def vector(text, default):
    result = np.array([float(v) for v in (text or default).split()])
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError('3要素の有限ベクトルが必要です')
    return result


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm == 0 or not np.isfinite(norm):
        raise ValueError('回転軸が不正です')
    x, y, z = axis / norm
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)


def origin(element):
    result = np.eye(4)
    if element is not None:
        result[:3, 3] = vector(element.get('xyz'), '0 0 0')
        r, p, y = vector(element.get('rpy'), '0 0 0')
        result[:3, :3] = (rotation([0, 0, 1], y) @ rotation([0, 1, 0], p)
                          @ rotation([1, 0, 0], r))
    return result


class GravityModel:
    """固定・回転関節から成る単一URDFツリー。重力ベクトルはルート座標系。"""

    def __init__(self, xml, gravity=(0, 0, -9.81)):
        try:
            robot = ET.fromstring(xml)
            if robot.tag != 'robot' or any('xacro' in e.tag for e in robot.iter()):
                raise ValueError('展開済みURDFが必要です')
            self.gravity = np.asarray(gravity, dtype=float)
            if self.gravity.shape != (3,) or not np.isfinite(self.gravity).all() or np.linalg.norm(self.gravity) == 0:
                raise ValueError('重力ベクトルが不正です')
            self.links = {}
            for link in robot.findall('link'):
                name = link.attrib['name']
                if name in self.links:
                    raise ValueError('リンク名が重複しています')
                inertial = link.find('inertial')
                # inertialなしは質量ゼロ（tool0等）。校正時は部品の記載漏れに注意。
                mass = 0. if inertial is None else float(inertial.find('mass').attrib['value'])
                com = np.zeros(3) if inertial is None else origin(inertial.find('origin'))[:3, 3]
                if not math.isfinite(mass) or mass < 0:
                    raise ValueError('質量は非負有限値が必要です')
                self.links[name] = (mass, com)
            pending, children, names = [], set(), set()
            for joint in robot.findall('joint'):
                name, kind = joint.attrib['name'], joint.attrib['type']
                parent, child = joint.find('parent').attrib['link'], joint.find('child').attrib['link']
                if (kind not in ('fixed', 'revolute', 'continuous') or joint.find('mimic') is not None
                        or name in names or child in children
                        or parent not in self.links or child not in self.links):
                    raise ValueError('未対応または不正な関節です')
                axis_element = joint.find('axis')
                axis = vector(None if axis_element is None else axis_element.get('xyz'), '1 0 0')
                if np.linalg.norm(axis) == 0:
                    raise ValueError('回転軸がゼロです')
                pending.append((name, kind, parent, child, origin(joint.find('origin')), axis / np.linalg.norm(axis)))
                names.add(name)
                children.add(child)
            roots = set(self.links) - children
            if len(roots) != 1:
                raise ValueError('単一ツリーのURDFが必要です')
            self.root = roots.pop()
            visited, self.joints = {self.root}, []
            while pending:
                ready = [j for j in pending if j[2] in visited]
                if not ready:
                    raise ValueError('URDFに循環または非接続リンクがあります')
                for joint in ready:
                    self.joints.append(joint)
                    visited.add(joint[3])
                    pending.remove(joint)
            self.joint_names = {j[0] for j in self.joints if j[1] != 'fixed'}
        except (ValueError, KeyError, AttributeError, TypeError, ET.ParseError) as exc:
            raise ConfigurationError(f'重力計算用URDFが不正です: {exc}') from exc

    def torques(self, positions):
        """重力を打ち消すトルク [Nm]。固定リンクの重量も上流へ加算する。"""
        if self.joint_names - positions.keys() or not all(math.isfinite(float(positions[n])) for n in self.joint_names):
            raise SafetyViolationError('重力計算に必要な関節角度が不足または非有限です')
        transforms, ancestors = {self.root: np.eye(4)}, {self.root: []}
        axes, points, result = {}, {}, {n: 0. for n in self.joint_names}
        for name, kind, parent, child, offset, axis in self.joints:
            frame = transforms[parent] @ offset
            active = list(ancestors[parent])
            motion = np.eye(4)
            if kind != 'fixed':
                axes[name], points[name] = frame[:3, :3] @ axis, frame[:3, 3]
                motion[:3, :3] = rotation(axis, positions[name])
                active.append(name)
            frame = frame @ motion
            transforms[child], ancestors[child] = frame, active
            mass, com = self.links[child]
            world_com = frame[:3, :3] @ com + frame[:3, 3]
            for upstream in active:
                result[upstream] -= float(np.dot(axes[upstream], np.cross(world_com - points[upstream], mass * self.gravity)))
        return result


class GravityController:
    """検証済みの軸別設定、電流制限、変化量制限を保持する。"""

    def __init__(self, path, arm):
        try:
            path = Path(path)
            raw = yaml.safe_load(path.read_text(encoding='utf-8'))
            if raw.get('model_calibrated') is not True:
                raise ValueError('model_calibrated: trueには質量・重心・軸・原点の校正が必要です')
            urdf = Path(raw['urdf_file'])
            if not urdf.is_absolute():
                urdf = path.parent / urdf
            self.model = GravityModel(urdf.read_text(encoding='utf-8'), raw.get('gravity_base', [0, 0, -9.81]))
            self.settings = raw['joints']
            self.arm = arm
            self.by_name = {j.name: j for j in arm.joints}
            if (not isinstance(self.settings, dict) or not self.settings
                    or set(self.settings) - self.model.joint_names
                    or self.model.joint_names != set(self.by_name)
                    or 'gripper_joint' in self.settings):
                raise ValueError('補償対象軸・URDF関節名とアーム設定が一致しません')
            for name, cfg in self.settings.items():
                for key in ('torque_constant_nm_per_a', 'max_current_a', 'current_ramp_a_per_s'):
                    value = float(cfg[key])
                    if not math.isfinite(value) or value <= 0:
                        raise ValueError(f'{name}.{key}は正の有限値が必要です')
                for key, default, upper in (('compensation_ratio', 0.2, 1.), ('damping_nm_s', 0., math.inf)):
                    value = float(cfg.get(key, default))
                    if not math.isfinite(value) or not 0 <= value <= upper:
                        raise ValueError(f'{name}.{key}が範囲外です')
            self.reset()
        except (OSError, ValueError, KeyError, TypeError, AttributeError, yaml.YAMLError) as exc:
            raise ConfigurationError(f'自重補償設定が不正です: {exc}') from exc

    def reset(self):
        self.previous = {name: 0. for name in self.settings}

    def currents(self, snapshot, dt):
        if not math.isfinite(dt) or not 0 < dt <= .2 or not snapshot.communication_ok:
            raise SafetyViolationError('自重補償の制御周期超過または通信異常')
        for joint in self.arm.joints:
            s = snapshot.joints[joint.name]
            if (not all(math.isfinite(v) for v in (s.position, s.velocity, s.temperature))
                    or not joint.lower_limit <= s.position <= joint.upper_limit
                    or s.hardware_error or s.temperature >= 70):
                raise SafetyViolationError(f'{joint.name}: 自重補償中の状態異常・温度上昇・可動域超過')
        torques = self.model.torques({n: s.position for n, s in snapshot.joints.items()})
        result = {}
        for name, cfg in self.settings.items():
            joint = self.by_name[name]
            torque = (float(cfg.get('compensation_ratio', .2)) * torques[name]
                      - float(cfg.get('damping_nm_s', 0)) * snapshot.joints[name].velocity)
            current = joint.direction * torque / (float(cfg['torque_constant_nm_per_a']) * joint.gear_ratio)
            if not math.isfinite(current):
                raise SafetyViolationError(f'{name}: 補償電流の計算が非有限値です')
            step = float(cfg['current_ramp_a_per_s']) * dt
            limit = float(cfg['max_current_a'])
            result[name] = float(np.clip(np.clip(current, self.previous[name] - step, self.previous[name] + step), -limit, limit))
        return result
