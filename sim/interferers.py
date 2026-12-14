"""Declared fan/curtain RF hypotheses, sampled within each chirp burst.

These are geometric stress models, not measured RCS/material fits. Literature
and the retained old-model comparison are documented in INTERFERER-MODELS.md.
"""

from dataclasses import dataclass
import numpy as np
from .model import TrajectoryScatterer


@dataclass(frozen=True)
class RotorPatch:
    center: np.ndarray
    basis: np.ndarray
    radius: float
    frequency: float
    angle: float
    peak_rcs: float

    def __call__(self, times):
        angle = 2 * np.pi * self.frequency * times + self.angle
        c, s = np.cos(angle), np.sin(angle)
        direction = c[..., None] * self.basis[:, 0] + s[..., None] * self.basis[:, 1]
        tangent = -s[..., None] * self.basis[:, 0] + c[..., None] * self.basis[:, 1]
        position = self.center + self.radius * direction
        velocity = 2 * np.pi * self.frequency * self.radius * tangent
        line = self.center / np.linalg.norm(self.center)
        projection = np.sum(direction * line, axis=-1)
        # A low diffuse floor plus narrow broadside blade flashes. Two coherent
        # radial samples also retain the blade's range/phase extent.
        flash = 0.03 + 0.97 * np.exp(-((projection / 0.18) ** 2))
        return position, velocity, self.peak_rcs * flash


@dataclass(frozen=True)
class CurtainPatch:
    center: np.ndarray
    rotation: np.ndarray
    amplitude: float
    frequency: float
    phase: float
    second_phase: float
    mode: float
    rcs: float

    def __call__(self, times):
        angle = 2 * np.pi * self.frequency * times + self.phase
        second = 2 * np.pi * self.frequency * np.sqrt(2) * times + self.second_phase
        displacement = np.zeros(times.shape + (3,))
        velocity = np.zeros_like(displacement)
        displacement[..., 1] = self.amplitude * (np.sin(angle) + 0.3 * np.sin(second))
        velocity[..., 1] = (
            self.amplitude
            * 2
            * np.pi
            * self.frequency
            * (np.cos(angle) + 0.3 * np.sqrt(2) * np.cos(second))
        )
        # A small lateral folding mode keeps the surface spatially extended;
        # its derivative is consistent with the positions used in RF phase.
        displacement[..., 0] = 0.15 * self.amplitude * np.sin(second + self.mode)
        velocity[..., 0] = (
            0.15
            * self.amplitude
            * 2
            * np.pi
            * self.frequency
            * np.sqrt(2)
            * np.cos(second + self.mode)
        )
        return (
            self.center + displacement @ self.rotation.T,
            velocity @ self.rotation.T,
            np.full(times.shape, self.rcs),
        )


def interferers(
    kind,
    time=0.0,
    *,
    seed=6843,
    shift=None,
    rotation=None,
    gain=1.0,
    phase=0.0,
    curtain_rcs=0.12,
):
    """Return six patches per requested object, in the shared room coordinates.

    ``time`` is accepted for the scene API; the patch renderer evaluates absolute
    per-chirp time, so no frame-held position/velocity approximation is used.
    Fan peak RCS is 0.04 m² per blade (three blades); curtain nominal sum of patch
    RCS is 0.12 m². ``curtain_rcs=.24`` retains the old total as a stronger stress.
    Units and specular assumptions are simulator parameters, not device facts.
    """
    del time
    if kind == "both":
        kind = "fan_curtain"
    if kind not in ("fan_only", "curtain_only", "fan_curtain"):
        raise ValueError("unknown interferer " + str(kind))
    shift = np.zeros(3) if shift is None else np.asarray(shift, float)
    rotation = np.eye(3) if rotation is None else np.asarray(rotation, float)
    rng = np.random.default_rng(seed + 0xFAB)
    patches = []
    frequency = rng.uniform(6.2, 7.8)
    rotor_phase = rng.uniform(0, 2 * np.pi)
    # Horizontal rotor tilted up to 15 degrees: ceiling-fan-like geometry.
    tilt = rng.uniform(-np.pi / 12, np.pi / 12)
    basis = rotation @ np.array([[1.0, 0.0], [0.0, np.cos(tilt)], [0.0, np.sin(tilt)]])
    if kind != "curtain_only":
        center = rotation @ np.array([1.5, 4.0, 0.35]) + shift
        for blade in range(3):
            for radius in (0.05, 0.15):
                sample = RotorPatch(
                    center,
                    basis,
                    radius,
                    frequency,
                    rotor_phase + blade * 2 * np.pi / 3,
                    0.04 * gain / 4,
                )
                patches.append(TrajectoryScatterer(sample, phase))
    sway_frequency = rng.uniform(0.14, 0.22)
    sway_amplitude = rng.uniform(0.05, 0.085)
    sway_phase, second_phase = rng.uniform(0, 2 * np.pi, 2)
    patch_phases = rng.uniform(0, 2 * np.pi, 6)
    if kind != "fan_only":
        for row, z in enumerate((-0.4, 0.8)):
            for column, x in enumerate((-1.9, -1.3, -0.7)):
                index = row * 3 + column
                center = rotation @ np.array([x, 4.0, z]) + shift
                sample = CurtainPatch(
                    center,
                    rotation,
                    sway_amplitude * (1.0 - 0.35 * row),
                    sway_frequency,
                    sway_phase + 0.3 * column,
                    second_phase + 0.5 * column,
                    0.7 * column,
                    curtain_rcs * gain / 6,
                )
                patches.append(TrajectoryScatterer(sample, phase + patch_phases[index]))
    return patches


def metadata(seed=6843):
    patches = interferers("fan_curtain", seed=seed)
    rotor = patches[0].sample
    curtain = patches[-1].sample
    return dict(
        model="per-chirp rotor + two-mode extended curtain v1",
        fan=dict(
            blades=3,
            radius_m=0.2,
            quadrature_radii_m=[0.05, 0.15],
            rotation_hz=rotor.frequency,
            axis="approximately vertical, tilt <=15 degrees",
            flash="RCS factor .03+.97*exp(-(blade_LOS_projection/.18)^2)",
            blade_peak_rcs_m2=0.04,
            centroid_m=[1.5, 4.0, 0.35],
        ),
        curtain=dict(
            grid=[3, 2],
            width_m=1.2,
            height_m=1.2,
            mode_hz=[curtain.frequency, curtain.frequency * np.sqrt(2)],
            total_patch_rcs_m2=0.12,
            material="unspecified, not measured",
            phase="fixed independent patch phases, coherent RF sum",
            center_m=[-1.3, 4.0, 0.2],
        ),
    )
