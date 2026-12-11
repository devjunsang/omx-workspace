"""In-process transition interface for future RL and controller benchmarks."""
import math

import numpy as np

from .joints import CHANNELS


class AssemblyEnvironment:
    """Expose observations and keep simulation-only metrics available to evaluators."""

    def __init__(self, simulation, control_period_s, *, camera_observer=None, evaluate):
        if not math.isfinite(control_period_s) or control_period_s < simulation.model.opt.timestep:
            raise ValueError('Control period must be at least one simulation tick')
        self.sim = simulation
        self.period = control_period_s
        self.camera_observer = camera_observer
        self.evaluate = evaluate
        self._step = 0

    def observation(self):
        """Return the ordered state and optional camera observations."""
        result = {'observation.state': self.sim.state()}
        if self.camera_observer is not None:
            result.update(self.camera_observer(self.sim))
        return result

    def reset(self, *, positions=None):
        """Reset to a model or caller-selected start position."""
        self.sim.reset(positions)
        self._step = 0
        return self.observation()

    def step(self, action_rad):
        """Advance physical time and evaluate the transition with a caller's criteria."""
        self.sim.set_action(action_rad)
        self._step += 1
        while self.sim.data.time + self.sim.model.opt.timestep <= self._step * self.period + 1e-9:
            self.sim.step()
        reward, terminated, truncated, info = self.evaluate(self.sim)
        return self.observation(), reward, terminated, truncated, info

    @property
    def action_channels(self):
        """Return the same logical joint mapping used by replay and ACT."""
        return CHANNELS


def residual_action(base_rad, correction_rad, scale):
    """Combine finite vectors before the simulator's actuator limits."""
    base, correction = np.asarray(base_rad), np.asarray(correction_rad)
    if (base.shape != (12,) or correction.shape != (12,) or not np.isfinite(base).all()
            or not np.isfinite(correction).all() or not math.isfinite(scale) or scale < 0):
        raise ValueError('Residual action requires finite twelve-channel vectors and scale >= 0')
    return base + scale * correction
