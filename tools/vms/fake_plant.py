"""Deterministic in-repo fake plant speaking ``plcopen.plant/v1`` (D14).

This is the protocol reference implementation used by CI. It models a plain
first-order follower (or an exact echo with ``--echo``), an opt-in second-order
servo + torsional spring-damper-backlash load + encoder quantization model
(``--dynamics servo_load``, KB-121), and can be told to misbehave on purpose so
every rejection rule of the bridge contract has an executable counter-example.
It has no third-party dependencies and never reads the wall clock to advance
simulated time.
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import sys
import time
from typing import Any

PROTOCOL = "plcopen.plant/v1"
SUPPORTED_PERIODS_NS = [1_000_000, 500_000]
FOLLOW_ALPHA = 0.2
DYNAMICS_MODES = ("first_order", "servo_load")

PLANTS: dict[str, dict[str, Any]] = {
    "axis": {
        "kernel": "LinearAxisKernel",
        "joints": [{"name": "axis", "min": -0.1, "max": 0.3}],
        "faults": ["drive_fault", "encoder_loss"],
    },
    "so-arm101": {
        "kernel": "SOArm101Kernel",
        "joints": [
            {"name": "shoulder_pan", "min": -1.9, "max": 1.9},
            {"name": "shoulder_lift", "min": -1.7, "max": 1.7},
            {"name": "elbow_flex", "min": -1.6, "max": 1.6},
            {"name": "wrist_flex", "min": -1.6, "max": 1.6},
            {"name": "wrist_roll", "min": -1.8, "max": 1.8},
            {"name": "gripper", "min": -0.17, "max": 1.75},
        ],
        "faults": ["servo_overload"],
    },
}

HELLO_MISBEHAVIOURS = {
    "bad_protocol", "bad_units", "bad_kernel", "bad_profile", "bad_joint_count",
    "bad_joint_names", "bad_period", "bad_limits", "nan_limits", "overflow_limits",
}
STEP_MISBEHAVIOURS = {
    "clamp", "tick_skip", "tick_repeat", "nan", "missing", "wrong_type", "hang", "crash",
    "missing_fault", "overflow",
}
INPUT_DEFAULTS = {
    "positiveLimit": False,
    "negativeLimit": False,
    "homeSignal": False,
    "ready": True,
    "warning": False,
}


def _parse_toggle(text: str) -> tuple[str, int]:
    name, _, tick = text.partition("@")
    if name not in INPUT_DEFAULTS or not tick.isdigit():
        raise argparse.ArgumentTypeError(f"bad --toggle-input {text!r}")
    return name, int(tick)


def _require_positive_finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number > 0")
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise ValueError(f"{name} must be finite and > 0, got {value!r}")
    return number


def _require_non_negative_finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number >= 0")
    number = float(value)
    if not math.isfinite(number) or number < 0.0:
        raise ValueError(f"{name} must be finite and >= 0, got {value!r}")
    return number


class FakePlant:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.dynamics = getattr(args, "dynamics", "first_order")
        if self.dynamics not in DYNAMICS_MODES:
            raise ValueError(f"unknown --dynamics {self.dynamics!r}")
        if self.dynamics == "servo_load" and getattr(args, "echo", False):
            raise ValueError("--echo cannot be combined with --dynamics servo_load")

        raw_delay = getattr(args, "cmd_delay_ticks", 1)
        if isinstance(raw_delay, bool) or not isinstance(raw_delay, int) or raw_delay < 0:
            raise ValueError(f"--cmd-delay-ticks must be an integer >= 0, got {raw_delay!r}")
        self.cmd_delay_ticks = raw_delay
        self.servo_hz = _require_positive_finite(getattr(args, "servo_hz", 20.0), "--servo-hz")
        self.servo_damping = _require_non_negative_finite(
            getattr(args, "servo_damping", 0.05), "--servo-damping"
        )
        self.load_inertia = _require_positive_finite(
            getattr(args, "load_inertia", 0.001), "--load-inertia"
        )
        self.load_stiffness = _require_positive_finite(
            getattr(args, "load_stiffness", 10.0), "--load-stiffness"
        )
        self.load_friction = _require_non_negative_finite(
            getattr(args, "load_friction", 0.02), "--load-friction"
        )
        self.load_gap = _require_non_negative_finite(
            getattr(args, "load_gap", 0.002), "--load-gap"
        )
        self.encoder_counts_per_unit = _require_positive_finite(
            getattr(args, "encoder_counts_per_unit", 4096.0), "--encoder-counts-per-unit"
        )

        spec = PLANTS[args.plant]
        self.kernel = spec["kernel"]
        self.joints = [dict(joint) for joint in spec["joints"]]
        if getattr(args, "axis_max", None) is not None:
            self.joints[0]["max"] = args.axis_max
        self.faults = list(spec["faults"])
        count = len(self.joints)
        self.position = [0.0] * count
        self.velocity = [0.0] * count
        self.motor_position = [0.0] * count
        self.motor_velocity = [0.0] * count
        self.load_position = [0.0] * count
        self.load_velocity = [0.0] * count
        self.cmd_fifo: list[deque[float]] = [
            deque([0.0] * self.cmd_delay_ticks) for _ in range(count)
        ]
        self.period_ns: int | None = None
        self.period_s = 0.0
        self.fault: str | None = None
        self.encoder = "Normal"
        self.profile = ""

    def hello(self, message: dict[str, Any]) -> dict[str, Any]:
        period_ns = message.get("period_ns")
        if type(period_ns) is not int or period_ns not in SUPPORTED_PERIODS_NS:
            raise ValueError(f"unsupported hello period_ns: {period_ns!r}")
        self.profile = str(message.get("profile", ""))
        self.period_ns = period_ns
        self.period_s = period_ns * 1e-9
        joints = [dict(joint) for joint in self.joints]
        reply: dict[str, Any] = {
            "type": "hello",
            "protocol": PROTOCOL,
            "kernel": self.kernel,
            "profile": self.profile,
            "units": "SI",
            "period_ns_supported": list(SUPPORTED_PERIODS_NS),
            "joints": joints,
            "faults": list(self.faults),
        }
        bad = self.args.misbehave
        if bad == "bad_protocol":
            reply["protocol"] = "plcopen.plant/v0"
        elif bad == "bad_units":
            reply["units"] = "mm"
        elif bad == "bad_kernel":
            reply["kernel"] = "SomethingElse"
        elif bad == "bad_profile":
            reply["profile"] = "Logic"
        elif bad == "bad_joint_count":
            reply["joints"] = joints + [{"name": "extra", "min": -1.0, "max": 1.0}]
        elif bad == "bad_joint_names":
            joints[0]["name"] = "renamed"
        elif bad == "bad_period":
            reply["period_ns_supported"] = [2_000_000]
        elif bad == "bad_limits":
            joints[0]["min"] = joints[0]["max"]
        elif bad == "nan_limits":
            joints[0]["max"] = math.inf
        elif bad == "overflow_limits":
            joints[0]["max"] = 10**400
        return reply

    def reset(self, message: dict[str, Any]) -> dict[str, Any]:
        if self.dynamics != "servo_load":
            self.position = [float(value) for value in message["positions"]]
            self.velocity = [0.0] * len(self.position)
            return {"type": "reset", "positions": list(self.position)}

        initial = [float(value) for value in message["positions"]]
        count = len(initial)
        self.motor_position = list(initial)
        self.motor_velocity = [0.0] * count
        self.load_position = list(initial)
        self.load_velocity = [0.0] * count
        self.cmd_fifo = [deque([pos] * self.cmd_delay_ticks) for pos in initial]
        scale = self.encoder_counts_per_unit
        self.position = [round(pos * scale) / scale for pos in initial]
        self.velocity = [0.0] * count
        return {"type": "reset", "positions": list(self.position)}

    def _step_servo_load(self, positions: list[float], period_s: float) -> None:
        if (
            isinstance(period_s, bool)
            or not isinstance(period_s, (int, float))
            or not math.isfinite(period_s)
            or period_s <= 0.0
        ):
            raise ValueError(f"period_s must be finite and > 0, got {period_s!r}")
        w = 2.0 * math.pi * self.servo_hz
        a = self.servo_damping * w
        if self.servo_damping < 1.0:
            b = w * math.sqrt(1.0 - self.servo_damping * self.servo_damping)
            decay = math.exp(-a * period_s)
            c = decay * math.cos(b * period_s)
            xv = decay * (period_s if b == 0.0 else math.sin(b * period_s) / b)
        elif self.servo_damping == 1.0:
            decay = math.exp(-a * period_s)
            c = decay
            xv = decay * period_s
        else:
            beta = w * math.sqrt(self.servo_damping * self.servo_damping - 1.0)
            e1 = math.exp((-a + beta) * period_s)
            e2 = math.exp((-a - beta) * period_s)
            c = 0.5 * (e1 + e2)
            xv = 0.5 * (e1 - e2) / beta
        xx = c + a * xv
        vx = -w * w * xv
        vv = c - a * xv

        h = period_s / 10.0
        inertia = self.load_inertia
        stiffness = self.load_stiffness
        friction = self.load_friction
        gap = self.load_gap
        scale = self.encoder_counts_per_unit
        mass = inertia + h * friction
        denominator = mass + h * h * stiffness

        for joint, target in enumerate(positions):
            fifo = self.cmd_fifo[joint]
            if self.cmd_delay_ticks > 0:
                delayed_cmd = fifo.popleft()
                fifo.append(target)
            else:
                delayed_cmd = target

            m_pos = self.motor_position[joint]
            m_vel = self.motor_velocity[joint]
            rel_x = m_pos - delayed_cmd
            next_m_pos = delayed_cmd + xx * rel_x + xv * m_vel
            next_m_vel = vx * rel_x + vv * m_vel
            self.motor_position[joint] = next_m_pos
            self.motor_velocity[joint] = next_m_vel

            l_pos = self.load_position[joint]
            l_vel = self.load_velocity[joint]
            for _ in range(10):
                free_vel = (inertia / mass) * l_vel
                gap_error = next_m_pos - (l_pos + h * free_vel)
                if gap_error > gap:
                    contact = gap_error - gap
                elif gap_error < -gap:
                    contact = gap_error + gap
                else:
                    contact = 0.0
                l_vel = free_vel + h * stiffness * contact / denominator
                l_pos = l_pos + h * l_vel
            self.load_position[joint] = l_pos
            self.load_velocity[joint] = l_vel

            previous = self.position[joint]
            quantized = round(l_pos * scale) / scale
            self.position[joint] = quantized
            self.velocity[joint] = (quantized - previous) / period_s

    def step(self, message: dict[str, Any]) -> dict[str, Any] | None:
        if self.period_ns is None:
            raise ValueError("step requires a negotiated hello period_ns")
        raw_period_ns = message.get("period_ns", self.period_ns)
        if type(raw_period_ns) is not int or raw_period_ns != self.period_ns:
            raise ValueError(
                f"step period_ns {raw_period_ns!r} differs from negotiated {self.period_ns}"
            )

        tick = int(message["tick"])
        command = message["command"]
        positions = [float(value) for value in command["position"]]
        velocities = [float(value) for value in command["velocity"]]
        inject = message.get("inject")
        if inject == "encoder_loss":
            self.encoder = "Lost"
        elif inject is not None:
            self.fault = str(inject)

        if self.dynamics == "servo_load":
            self._step_servo_load(positions, self.period_s)
        else:
            for joint, target in enumerate(positions):
                previous = self.position[joint]
                if self.args.echo:
                    self.position[joint] = target
                    self.velocity[joint] = velocities[joint]
                else:
                    self.position[joint] = previous + FOLLOW_ALPHA * (target - previous)
                    self.velocity[joint] = (self.position[joint] - previous) / self.period_s

        inputs = dict(INPUT_DEFAULTS)
        include_warning = False
        for name, at_tick in self.args.toggle_input:
            if tick >= at_tick:
                inputs[name] = not INPUT_DEFAULTS[name]
                include_warning = include_warning or name == "warning"
        if not include_warning:
            del inputs["warning"]  # exercises "missing warning means false"

        reply: dict[str, Any] = {
            "type": "state",
            "tick": tick,
            "applied": {"position": positions, "velocity": velocities},
            "measured": {"position": list(self.position), "velocity": list(self.velocity)},
            "fault": self.fault,
            "encoderStatus": self.encoder,
            "inputs": inputs,
        }
        if self.args.misbehave in STEP_MISBEHAVIOURS and tick == self.args.at_tick:
            bad = self.args.misbehave
            if bad == "clamp":
                reply["applied"]["position"] = [value * (1.0 - 1e-15) + 1e-300
                                                for value in positions]
            elif bad == "tick_skip":
                reply["tick"] = tick + 1
            elif bad == "tick_repeat":
                reply["tick"] = tick - 1
            elif bad == "nan":
                reply["measured"]["position"][0] = math.nan
            elif bad == "missing":
                del reply["measured"]
            elif bad == "missing_fault":
                del reply["fault"]
            elif bad == "overflow":
                reply["measured"]["position"][0] = 10**400
            elif bad == "wrong_type":
                reply["fault"] = 5
            elif bad == "hang":
                time.sleep(3600)
            elif bad == "crash":
                return None
        return reply


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plant", choices=sorted(PLANTS), required=True)
    parser.add_argument("--echo", action="store_true",
                        help="measured = applied command (exact 1-tick-delay oracle)")
    parser.add_argument("--dynamics", choices=DYNAMICS_MODES, default="first_order",
                        help="plant dynamics mode (default: first_order)")
    parser.add_argument("--cmd-delay-ticks", type=int, default=1)
    parser.add_argument("--servo-hz", type=float, default=20.0)
    parser.add_argument("--servo-damping", type=float, default=0.05)
    parser.add_argument("--load-inertia", type=float, default=0.001)
    parser.add_argument("--load-stiffness", type=float, default=10.0)
    parser.add_argument("--load-friction", type=float, default=0.02)
    parser.add_argument("--load-gap", type=float, default=0.002)
    parser.add_argument("--encoder-counts-per-unit", type=float, default=4096.0)
    parser.add_argument("--misbehave", choices=sorted(HELLO_MISBEHAVIOURS | STEP_MISBEHAVIOURS))
    parser.add_argument("--at-tick", type=int, default=0)
    parser.add_argument("--toggle-input", type=_parse_toggle, action="append", default=[])
    parser.add_argument("--axis-max", type=float)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        plant = FakePlant(args)
    except ValueError as error:
        sys.stderr.write(f"fake_plant: {error}\n")
        return 2

    for line in sys.stdin:
        message = json.loads(line)
        kind = message.get("type")
        if kind == "hello":
            reply = plant.hello(message)
        elif kind == "reset":
            reply = plant.reset(message)
        elif kind == "step":
            reply = plant.step(message)
            if reply is None:
                return 3  # simulated crash: exit without answering
        elif kind == "bye":
            return 0
        else:
            return 4
        sys.stdout.write(json.dumps(reply) + "\n")
        sys.stdout.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
