"""Causal horizontal output correction driven by registered 2D translations."""

from dataclasses import dataclass
import math


POSITION_TIME_S = 2.0
VELOCITY_TIME_S = 0.35
MAX_SPEED_MPS = 1.0
TARGET_DELAY_S = 0.02
TARGET_MAX_AGE_S = 0.25


@dataclass
class Correction:
    offset: tuple[float, float] = (0.0, 0.0)
    velocity: tuple[float, float] = (0.0, 0.0)

    def advance(self, dt, target):
        """Integrate a bounded correction velocity with continuous position.

        A missing target commands zero correction velocity. Its remaining
        velocity decays, leaving the accumulated displacement in place.
        """
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Correction time must advance")
        if target is None:
            command = (0.0, 0.0)
        else:
            command = tuple((d - c) / POSITION_TIME_S for d, c in zip(target, self.offset))
            speed = math.hypot(*command)
            if speed > MAX_SPEED_MPS:
                command = tuple(v * MAX_SPEED_MPS / speed for v in command)
        fraction = -math.expm1(-dt / VELOCITY_TIME_S)
        self.offset = tuple(c + u * dt + (v - u) * VELOCITY_TIME_S * fraction
                            for c, v, u in zip(self.offset, self.velocity, command))
        self.velocity = tuple(v + (u - v) * fraction for v, u in zip(self.velocity, command))


class ProfileStream:
    """Use only the most recently published registration, including explicit gaps."""

    def __init__(self, samples):
        self.samples = iter(samples)
        self.pending = next(self.samples, None)
        self.latest = None
        self.accepted = 0

    def observe(self, epoch_s, published_s):
        while self.pending is not None and self.pending["published_s"] + TARGET_DELAY_S <= published_s:
            if self.pending["epoch_s"] > epoch_s:
                raise ValueError("Profile target describes a future navigation epoch")
            self.latest = self.pending
            self.pending = next(self.samples, None)
            if self.latest["profile_translation"] is not None:
                self.accepted += 1
        if self.latest is None or published_s - self.latest["published_s"] - TARGET_DELAY_S > TARGET_MAX_AGE_S:
            return None
        return self.latest["profile_translation"]
