"""URDFに基づくリンク位置の順運動学（ROS非依存）。"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np

from .exceptions import ConfigurationError, SafetyViolationError
from .gravity import origin, rotation, vector


class ForwardKinematics:
    """展開済みURDFのルートから指定リンクまでの位置を計算する。"""

    def __init__(self, xml: str, target_link: str = 'tool0') -> None:
        try:
            robot = ET.fromstring(xml)
            if robot.tag != 'robot' or any('xacro' in element.tag for element in robot.iter()):
                raise ValueError('展開済みURDFが必要です')

            links = [link.attrib['name'] for link in robot.findall('link')]
            if len(links) != len(set(links)):
                raise ValueError('リンク名が重複しています')
            link_names = set(links)
            candidates = [name for name in links
                          if name == target_link or name.endswith('_' + target_link)]
            if len(candidates) != 1:
                raise ValueError(f'対象リンク {target_link!r} を一意に特定できません')
            self.target_link = candidates[0]

            by_child = {}
            children = set()
            joint_names = set()
            for joint in robot.findall('joint'):
                name = joint.attrib['name']
                kind = joint.attrib['type']
                parent = joint.find('parent').attrib['link']
                child = joint.find('child').attrib['link']
                if (kind not in ('fixed', 'revolute', 'continuous')
                        or joint.find('mimic') is not None
                        or parent not in link_names or child not in link_names
                        or child in children or name in joint_names):
                    raise ValueError('未対応または不正な関節です')
                axis_element = joint.find('axis')
                axis = vector(None if axis_element is None else axis_element.get('xyz'), '1 0 0')
                norm = np.linalg.norm(axis)
                if norm == 0:
                    raise ValueError('回転軸がゼロです')
                by_child[child] = (name, kind, parent, child,
                                   origin(joint.find('origin')), axis / norm)
                children.add(child)
                joint_names.add(name)

            roots = link_names - children
            if len(roots) != 1:
                raise ValueError('単一ツリーのURDFが必要です')
            root = roots.pop()

            chain = []
            current = self.target_link
            visited = set()
            while current in by_child:
                if current in visited:
                    raise ValueError('URDFに循環があります')
                visited.add(current)
                joint = by_child[current]
                chain.append(joint)
                current = joint[2]
            self.root_link = current
            if self.root_link != root:
                raise ValueError('対象リンクがURDFルートへ接続されていません')
            self._chain = tuple(reversed(chain))
            self.joint_names = tuple(joint[0] for joint in self._chain if joint[1] != 'fixed')
            if not self._chain:
                raise ValueError('ルートと対象リンクの間に関節がありません')
        except (ValueError, KeyError, AttributeError, TypeError, ET.ParseError) as exc:
            raise ConfigurationError(f'順運動学用URDFが不正です: {exc}') from exc

    def position(self, positions) -> tuple[float, float, float]:
        """対象リンク原点のルート座標系でのXYZ位置[m]を返す。"""

        missing = set(self.joint_names) - positions.keys()
        if missing:
            raise SafetyViolationError(f'順運動学に必要な関節角度が不足しています: {sorted(missing)}')
        if not all(math.isfinite(float(positions[name])) for name in self.joint_names):
            raise SafetyViolationError('順運動学の関節角度に非有限値があります')

        transform = np.eye(4)
        for name, kind, _parent, _child, offset, axis in self._chain:
            transform = transform @ offset
            if kind != 'fixed':
                motion = np.eye(4)
                motion[:3, :3] = rotation(axis, float(positions[name]))
                transform = transform @ motion
        xyz = transform[:3, 3]
        return float(xyz[0]), float(xyz[1]), float(xyz[2])
