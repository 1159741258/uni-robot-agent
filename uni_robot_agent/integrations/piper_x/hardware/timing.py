"""FK-based path timing with continuous derivative enclosures between proof points."""
from __future__ import annotations

import heapq
import math
from typing import TYPE_CHECKING, Callable

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import brentq

from ..body.core.contract import DeviceError, ErrorCode

if TYPE_CHECKING:
    from .path import JointTrajectory
    from .planning import RobotGeometry

MAX_TIMING_INTERVALS = 4096
TIMING_RELATIVE_GAP = .005


def blend(u):
    return u**3 * (10 + u * (-15 + 6*u))


def blend_derivatives(u):
    return 30*u**2*(1-u)**2, 60*u*(1-u)*(1-2*u), 60-360*u+360*u**2


def quadratic_range(a, b, c, left, right):
    vertex = np.clip(np.divide(-b, 2*a, out=np.zeros_like(a), where=a != 0), left, right)
    values = [(a*x+b)*x+c for x in (left, right, vertex)]
    return np.minimum.reduce(values), np.maximum.reduce(values)


def blend_bounds(left, right):
    points = np.array([left, right, np.clip(.5, left, right),
                       np.clip((3-math.sqrt(3))/6, left, right),
                       np.clip((3+math.sqrt(3))/6, left, right)])
    return np.max(np.abs(blend_derivatives(points)), axis=1)


class TrajectoryTiming:
    """Retime an unchanged joint curve and certify its final continuous time law.

    FK derivatives propose a local clock. Analytic cubic/quintic bounds and a
    serial-chain jerk enclosure certify speed and acceleration on every interval.
    Refinement improves tightness; its finite budget never removes an enclosure.
    """

    def __init__(self, trajectory: JointTrajectory, geometry: RobotGeometry,
                 minimum_duration: float, checkpoint: Callable[[], None]):
        self.trajectory, self.geometry = trajectory, geometry
        self.checkpoint = checkpoint
        self.period = 1 / geometry.installation.robot.control_frequency_hz
        self.samples = {}
        self.limits = [geometry.installation.calibration.arms[n].motion_limits for n in trajectory.names]
        self.radii = []
        for name in trajectory.names:
            calibration = geometry.installation.calibration.arms[name]
            flange = geometry.reach + np.linalg.norm(np.asarray(calibration.T_tip_from_flange)[:3, 3])
            self.radii.append(np.array([flange, flange + np.linalg.norm(np.asarray(calibration.T_flange_from_grasp)[:3, 3]), 1.]))
        knots = [brentq(lambda u: blend(u)-s, 0., 1., xtol=5e-15)
                 for s in trajectory.knots[1:-1]]
        nodes = np.unique(np.r_[np.linspace(0., 1., 129), knots])
        density = []
        for u in nodes:
            qd, velocity, _ = self.sample(u)
            density.append(self.factor(np.max(np.abs(qd), axis=1), np.linalg.norm(velocity, axis=2),
                                       np.zeros((len(self.limits), 2))))
        density = np.maximum(density, max(max(density) * .2, self.period))
        times = np.r_[0., np.cumsum(np.diff(nodes) * (density[:-1]+density[1:])/2)]
        self.clock = PchipInterpolator(nodes, times)
        # PCHIP is monotone. Mixing in a linear clock makes its derivative
        # strictly positive even where a monotone cubic can have zero slope.
        self.clock.c *= .99
        self.clock.c[2] += .01*times[-1]
        self.clock.c[3] += .01*times[-1]*nodes[:-1]
        self.clock_speed = self.clock.derivative()
        self.raw_duration = float(times[-1])
        lower = max(minimum_duration, self.period) / self.raw_duration
        intervals = []
        serial = 0
        for left, right in zip(nodes, nodes[1:]):
            upper, observed, evidence = self.interval(left, right)
            lower = max(lower, observed)
            heapq.heappush(intervals, (-upper, serial, left, right, evidence))
            serial += 1
        while len(intervals) < MAX_TIMING_INTERVALS and -intervals[0][0] > lower*(1+TIMING_RELATIVE_GAP):
            _, _, left, right, _ = heapq.heappop(intervals)
            middle = (left+right)/2
            for first, last in ((left, middle), (middle, right)):
                upper, observed, evidence = self.interval(first, last)
                lower = max(lower, observed)
                heapq.heappush(intervals, (-upper, serial, first, last, evidence))
                serial += 1
        scale = max(lower, -intervals[0][0]) * (1+1e-10)
        self.duration = self.raw_duration * scale
        if not math.isfinite(self.duration):
            raise DeviceError(ErrorCode.LIMIT_VIOLATION, "No finite continuous trajectory timing bound", stage="preflight")
        bounds = np.max([item[4] for item in intervals], axis=0)
        self.evidence = {"method": "fk_interval_clock", "proof_intervals": len(intervals),
            "relative_gap": max(0., -intervals[0][0]/lower-1),
            "arms": {name: {"joint_speed_rad_s": float(bounds[i, 0]/scale),
                "flange_speed_m_s": float(bounds[i, 1]/scale), "tcp_speed_m_s": float(bounds[i, 2]/scale),
                "rotation_speed_rad_s": float(bounds[i, 3]/scale),
                "flange_acceleration_m_s2": float(bounds[i, 4]/scale**2),
                "tcp_acceleration_m_s2": float(bounds[i, 5]/scale**2)} for i, name in enumerate(trajectory.names)}}
        self.samples.clear()

    def sample(self, u: float, index: int | None = None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        s = blend(u)
        if index is None:
            index = min(len(self.trajectory.knots)-2, max(0, np.searchsorted(self.trajectory.knots, s, side="right")-1))
        key = (float(u), index)
        if key not in self.samples:
            self.checkpoint()
            a, b, c, d = self.trajectory.curve.c[:, index]
            x = s-self.trajectory.knots[index]
            q = ((a*x+b)*x+c)*x+d
            first, second, _ = blend_derivatives(u)
            qd = (3*a*x*x+2*b*x+c)*first
            qdd = (6*a*x+2*b)*first**2 + (3*a*x*x+2*b*x+c)*second
            motion = [self.geometry.motion_derivatives(name, q[i], qd[i], qdd[i])
                      for i, name in enumerate(self.trajectory.names)]
            self.samples[key] = qd, np.array([m[0] for m in motion]), np.array([m[1] for m in motion])
        return self.samples[key]

    def factor(self, joints: np.ndarray, speed: np.ndarray, acceleration: np.ndarray) -> float:
        requirements = [0.]
        for i, limits in enumerate(self.limits):
            requirements.extend((joints[i]/limits.joint_speed_rad_s,
                self.period*joints[i]/limits.joint_step_rad,
                max(speed[i, :2])/limits.eef_speed_m_s,
                self.period*max(speed[i, :2])/limits.eef_step_m,
                speed[i, 2]/limits.eef_rotation_speed_rad_s,
                self.period*speed[i, 2]/limits.eef_rotation_step_rad,
                math.sqrt(max(acceleration[i])/limits.eef_accel_m_s2)))
        return float(max(requirements))

    def interval(self, left: float, right: float) -> tuple[float, float, np.ndarray]:
        middle, half = (left+right)/2, (right-left)/2
        qd, velocity, acceleration = self.sample(middle)
        g, gp = float(self.clock_speed(middle)), float(self.clock_speed(middle, 1))
        observed = self.factor(np.max(np.abs(qd/g), axis=1), np.linalg.norm(velocity/g, axis=2),
                               np.linalg.norm(acceleration/g**2-velocity*gp/g**3, axis=2)[:, :2])
        clock_index = min(len(self.clock.x)-2, np.searchsorted(self.clock.x, middle, side="right")-1)
        a, b, c, _ = self.clock.c[:, clock_index]
        lo, hi = left-self.clock.x[clock_index], right-self.clock.x[clock_index]
        gmin, _ = quadratic_range(np.asarray(3*a), np.asarray(2*b), np.asarray(c), lo, hi)
        if gmin <= 0:
            raise DeviceError(ErrorCode.LIMIT_VIOLATION, "Trajectory clock is not strictly increasing", stage="preflight")
        gpmax, gppmax = max(abs(6*a*lo+2*b), abs(6*a*hi+2*b)), abs(6*a)
        sleft, sright = blend(left), blend(right)
        first_index = max(0, np.searchsorted(self.trajectory.knots, np.nextafter(sleft, -np.inf), side="left")-1)
        last_index = min(len(self.trajectory.knots)-2, np.searchsorted(self.trajectory.knots, np.nextafter(sright, np.inf), side="right")-1)
        db1, db2, db3 = blend_bounds(left, right)
        proofs = []
        for index in range(first_index, last_index+1):
            a, b, c, _ = self.trajectory.curve.c[:, index]
            lo, hi = sleft-self.trajectory.knots[index], sright-self.trajectory.knots[index]
            low, high = quadratic_range(3*a, 2*b, c, lo, hi)
            qs = np.maximum(np.abs(low), np.abs(high))
            qss = np.maximum(np.abs(6*a*lo+2*b), np.abs(6*a*hi+2*b))
            b1 = qs*db1
            b2 = qss*db1**2+qs*db2
            b3 = np.abs(6*a)*db1**3+3*qss*db1*db2+qs*db3
            totals = np.stack([x.sum(axis=1) for x in (b1, b2, b3)])
            _, velocity, acceleration = self.sample(middle, index)
            upper = []
            for i, radius in enumerate(self.radii):
                v, acc = velocity[i], acceleration[i]
                one, two, three = totals[:, i]
                p1, p2, p3 = radius*one, radius*(two+one**2), radius*(three+3*one*two+one**3)
                # Taylor's remainder encloses the actual FK velocity. The jerk
                # bound also encloses every one-sided acceleration between nodes.
                second_bound = p3/gmin+2*p2*gpmax/gmin**2+p1*(gppmax/gmin**2+2*gpmax**2/gmin**3)
                acceleration_slope = p3/gmin**2+3*p2*gpmax/gmin**3+p1*gppmax/gmin**3+3*p1*gpmax**2/gmin**4
                dv = acc/g-v*gp/g**2
                vmax = np.maximum(np.linalg.norm(v/g-half*dv, axis=1), np.linalg.norm(v/g+half*dv, axis=1)) + .5*half**2*second_bound
                amax = np.linalg.norm(acc/g**2-v*gp/g**3, axis=1)+half*acceleration_slope
                upper.append(np.r_[np.max(b1[i]/gmin), vmax, amax[:2]])
            proofs.append(upper)
        evidence = np.max(proofs, axis=0)
        return self.factor(evidence[:, 0], evidence[:, 1:4], evidence[:, 4:]), observed, evidence

    def parameter_at(self, fraction: float) -> float:
        if not 0 <= fraction <= 1:
            raise ValueError("Trajectory fraction must lie in [0, 1]")
        if fraction in (0., 1.):
            return float(fraction)
        phase = brentq(lambda u: self.clock(u)-fraction*self.raw_duration, 0., 1., xtol=5e-15)
        return blend(phase)
