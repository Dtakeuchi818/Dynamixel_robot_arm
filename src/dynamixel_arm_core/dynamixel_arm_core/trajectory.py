"""ROS非依存の軌道形式、単調Hermite補間、制限検査。単位はradと秒。"""
from dataclasses import dataclass
import math

JOINTS = tuple(f"joint_{i}" for i in range(1, 7))

@dataclass(frozen=True)
class Trajectory:
    times: tuple
    positions: tuple
    joint_names: tuple = JOINTS

    gripper_positions: tuple = ()
    gripper_targets: tuple = ()

    @classmethod
    def from_dict(cls, data):
        if data.get("version") not in (1, 2) or data.get("units") != "rad":
            raise ValueError("version=1または2, units=rad が必要です")
        if tuple(data.get("joint_names", ())) != JOINTS:
            raise ValueError("joint_namesはjoint_1〜joint_6の順に指定してください")
        points = data["points"]
        result = cls(tuple(float(p["time"]) for p in points),
                     tuple(tuple(float(q) for q in p["positions"]) for p in points),
                     gripper_positions=tuple(float(p["gripper_position"]) for p in points) if data.get("version") == 2 else (),
                     gripper_targets=tuple(float(p["gripper_target"]) for p in points) if data.get("version") == 2 else ())
        result.check_shape()
        return result

    def check_shape(self):
        if len(self.times) < 2 or len(self.times) != len(self.positions):
            raise ValueError("軌道には2点以上の時刻と位置が必要です")
        if self.times[0] != 0 or any(not math.isfinite(t) for t in self.times):
            raise ValueError("時刻は有限値で先頭は0秒にしてください")
        if self.times[-1] > 3600 or any(b-a < .001 for a,b in zip(self.times,self.times[1:])):
            raise ValueError("時刻は昇順、間隔1 ms以上、全長3600秒以下にしてください")
        if any(len(q) != 6 or any(not math.isfinite(x) for x in q) for q in self.positions):
            raise ValueError("各点は有限な6関節角度で指定してください")

        if bool(self.gripper_positions) != bool(self.gripper_targets):
            raise ValueError('グリッパ実測と目標は両方必要です')
        if self.gripper_targets and (len(self.gripper_targets) != len(self.times)
                or len(self.gripper_positions) != len(self.times)
                or any(v not in (0, 1) for v in self.gripper_targets)
                or any(not math.isfinite(v) for v in self.gripper_positions)):
            raise ValueError('グリッパは各点の有限な実測角と二値目標が必要です')

    def to_dict(self):
        self.check_shape()
        points = [dict(time=t, positions=list(q)) for t,q in zip(self.times,self.positions)]
        if self.gripper_targets:
            for point, position, target in zip(points, self.gripper_positions, self.gripper_targets):
                point.update(gripper_position=position, gripper_target=int(target))
        return dict(version=2 if self.gripper_targets else 1, units="rad",
                    joint_names=list(JOINTS), points=points)

    def scaled(self, speed):
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("speedは正の有限値にしてください")
        return Trajectory(tuple(t/speed for t in self.times), self.positions, gripper_positions=self.gripper_positions, gripper_targets=self.gripper_targets)

    def velocities(self):
        """反転点で0、同方向区間で小さい傾きを選ぶ。両端は停止。"""
        self.check_shape()
        slopes = [[(b-a)/(tb-ta) for a,b in zip(qa,qb)]
                  for ta,tb,qa,qb in zip(self.times,self.times[1:],self.positions,self.positions[1:])]
        return [(0.,)*6] + [tuple(0. if a*b <= 0 else math.copysign(min(abs(a),abs(b)),a)
                                 for a,b in zip(left,right))
                            for left,right in zip(slopes,slopes[1:])] + [(0.,)*6]

    def validate(self, config, acceleration_limit=2.0):
        """コントローラと同じ3次補間の位置・速度・加速度極値を検査。"""
        self.check_shape()
        if not math.isfinite(acceleration_limit) or acceleration_limit <= 0:
            raise ValueError("加速度上限は正の有限値にしてください")
        if self.gripper_targets:
            if config.gripper is None:
                raise ValueError('グリッパ軌道にはconfigのgripper校正が必要です')
            g = next(j for j in config.joints if j.name == 'gripper_joint')
            if any(not g.lower_limit <= q <= g.upper_limit for q in self.gripper_positions):
                raise ValueError('グリッパ実測角が可動域外です')
        limits = {j.name:j for j in config.joints}
        velocity = self.velocities()
        for k in range(len(self.times)-1):
            h = self.times[k+1]-self.times[k]
            for j,name in enumerate(JOINTS):
                lim = limits[name]
                q0,q1 = self.positions[k][j], self.positions[k+1][j]
                v0,v1 = velocity[k][j], velocity[k+1][j]
                a = (2*(q0-q1)+h*(v0+v1))/h**3
                b = (3*(q1-q0)-h*(2*v0+v1))/h**2
                # 単調補間なので位置極値は端点。速度極値は加速度の根。
                if not all(lim.lower_limit <= q <= lim.upper_limit for q in (q0,q1)):
                    raise ValueError(f"{name}: 点{k}付近が可動域外です")
                candidates = [0.,h]
                if a and 0 < -b/(3*a) < h:
                    candidates.append(-b/(3*a))
                vmax = min(lim.velocity_limit, lim.max_command_step*50.)
                if max(abs(3*a*t*t+2*b*t+v0) for t in candidates) > vmax+1e-9:
                    raise ValueError(f"{name}: 区間{k}の速度超過。speedを下げてください")
                if max(abs(2*b),abs(6*a*h+2*b)) > acceleration_limit+1e-9:
                    raise ValueError(f"{name}: 区間{k}の加速度超過。speedを下げてください")
        return velocity
