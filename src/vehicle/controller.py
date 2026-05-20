"""Open-loop driving pattern: forward + periodic left/right steering, so the lidar
sees both translation and rotation while scanning the landmarks."""

import math


class SteeringPatternController:
    """Apply a periodic steering command while holding the accelerator constant.

    Two waveforms are supported:
      * ``"sine"``  - continuous smooth weaving, ``steer(t) = amp * sin(2*pi*t/T)``.
                      The vehicle is always turning, which is the most useful pattern
                      for checking whether lidar returns deform during rotation.
      * ``"square"`` - four-phase cycle ``straight -> left -> straight -> right``.

    Args:
        accelerator: drive-basic accelerator value, 0..1.
        pattern_period_s: period of one full steering cycle (s).
        steer_amplitude: peak |steer| value, 0..1 (mapped onto max_steer_angle).
        warmup_s: time at the very start with zero accelerator/steer, to let the
            chassis settle before driving.
        mode: ``"sine"`` (default) or ``"square"``.
    """

    SQUARE_PHASES = ("straight", "left", "straight", "right")

    def __init__(
        self,
        accelerator: float,
        pattern_period_s: float,
        steer_amplitude: float,
        warmup_s: float,
        mode: str = "sine",
    ):
        self._accelerator = float(accelerator)
        self._period = float(pattern_period_s)
        self._steer_amp = float(steer_amplitude)
        self._warmup = float(warmup_s)
        mode = str(mode).lower()
        if mode not in ("sine", "square"):
            raise ValueError(f"Unsupported steering mode: {mode!r}")
        self._mode = mode

    def command(self, sim_time_s: float):
        """Return (accelerator, steer, brake0) for the given simulation time."""
        if sim_time_s < self._warmup:
            return 0.0, 0.0, 0.0

        t = sim_time_s - self._warmup
        if self._mode == "sine":
            steer = self._steer_amp * math.sin(2.0 * math.pi * t / self._period)
        else:  # square wave: straight / left / straight / right
            phase_idx = int(t // self._period) % len(self.SQUARE_PHASES)
            phase = self.SQUARE_PHASES[phase_idx]
            if phase == "straight":
                steer = 0.0
            elif phase == "left":
                steer = +self._steer_amp
            else:  # right
                steer = -self._steer_amp

        return self._accelerator, steer, 0.0
