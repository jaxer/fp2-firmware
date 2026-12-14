"""Procedural scenarios. Sensor at origin, +y forward, +x right, +z up."""

from dataclasses import dataclass
import numpy as np
from .model import Scatterer
from .interferers import interferers


@dataclass(frozen=True)
class Scenario:
    name: str
    duration: float
    people: int = 0
    kind: str = "walk"

    def truth(self, t):
        if not 2 <= t < self.duration - 10 or self.people == 0:
            return {}
        result = {}
        for i in range(self.people):
            if self.kind in ("still", "lying", "fall", "wall"):
                x, y = 0.4, 3.0
            else:
                if self.people > 1:
                    # Distinct straight paths through the same centre: real crossings.
                    travel = 1.6 * np.sin(0.3 * (t - 2) + 0.5)
                    direction = i * np.pi / self.people
                    x, y = travel * np.cos(direction), 3 + travel * np.sin(direction)
                else:
                    x, y = 1.6 * np.sin(0.3 * (t - 2)), 3 + 0.7 * np.cos(0.3 * (t - 2))
            z = -0.2 if self.kind == "still" else 0.0
            if self.kind == "lying":
                z = -0.8
            if self.kind == "fall":
                z = -0.8 * np.clip((t - 8) / 0.7, 0, 1)
            result[i] = np.array([x, y, z])
        return result

    def scene(self, t, *, background=True):
        truth = self.truth(t)
        nxt = self.truth(t + 0.001)
        scatterers = []
        for identity, center in truth.items():
            v = (nxt.get(identity, center) - center) / 0.001
            # Torso, chest and limb points. Constant phases represent specular patches.
            for k, (dx, dz, rcs) in enumerate(
                [
                    (0, 0, 0.35),
                    (0, 0.15, 0.12),
                    (-0.2, -0.4, 0.08),
                    (0.2, -0.4, 0.08),
                    (-0.3, 0.05, 0.06),
                    (0.3, 0.05, 0.06),
                ]
            ):
                p = center + [dx, 0, dz]
                velocity = v.copy()
                if k == 1:
                    p[1] += 0.003 * np.sin(2 * np.pi * 0.3 * t)
                    velocity[1] += 0.003 * 2 * np.pi * 0.3 * np.cos(2 * np.pi * 0.3 * t)
                if k > 1 and self.kind == "walk":
                    rate, amp = 2 * np.pi * 1.4, 0.15
                    p[1] += amp * np.sin(rate * t + k * np.pi)
                    velocity[1] += amp * rate * np.cos(rate * t + k * np.pi)
                # Wall transmission is a declared -20 dB RCS hypothesis, not material inference.
                scatterers.append(
                    Scatterer(
                        p, velocity, rcs * (0.01 if self.kind == "wall" else 1), k * 1.7
                    )
                )
        if self.kind == "dog":
            for k in range(4):
                scatterers.append(
                    Scatterer(
                        np.array([0.7 * np.sin(t), 2.5 + 0.12 * k, -0.8]),
                        np.array([0.7 * np.cos(t), 0, 0]),
                        0.03,
                        k,
                    )
                )
        if self.kind == "fan":
            scatterers.extend(interferers("fan_curtain", t))
        # Sparse wall/furniture patches: deliberately avoid pretending to ray-trace a room.
        for k, p in enumerate(
            [[-2, 4, 0], [2, 4, 0], [-1, 5, -0.6], [1, 5, -0.6]] if background else []
        ):
            scatterers.append(Scatterer(np.array(p, float), np.zeros(3), 0.2, k * 2.3))
        return scatterers, truth


SCENARIOS = [
    Scenario("empty", 30),
    Scenario("fan_curtain", 30, kind="fan"),
    Scenario("walking_zones", 30, 1),
    Scenario("two_crossing", 30, 2),
    Scenario("three_crossing", 30, 3),
    Scenario("still_10min", 612, 1, "still"),
    Scenario("lying", 30, 1, "lying"),
    Scenario("fall", 30, 1, "fall"),
    Scenario("dog_only", 30, kind="dog"),
    Scenario("reflective_wall", 30, 1, "wall"),
]
