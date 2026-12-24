"""Pure protocol validation: no processes, devices, network or binding required."""

from io import StringIO
import math
from types import SimpleNamespace
import unittest
from unittest import mock

from tools.vms import fake_plant
from tools.vms import vms_plant_bridge as bridge


def state_reply(plant):
    count = 1 if plant == "axis" else 6
    return {
        "type": "state", "tick": 0,
        "applied": {"position": [0.0] * count, "velocity": [0.0] * count},
        "measured": {"position": [0.0] * count, "velocity": [0.0] * count},
        "fault": None, "encoderStatus": "Normal",
        "inputs": {"positiveLimit": False, "negativeLimit": False,
                   "homeSignal": False, "ready": True},
    }


def parse(reply, plant):
    count = 1 if plant == "axis" else 6
    return bridge.parse_state(reply, 0, [0.0] * count, [0.0] * count, plant)


class StateProtocolTest(unittest.TestCase):
    def test_fault_is_required_for_both_plants(self):
        for plant in ("axis", "so-arm101"):
            with self.subTest(plant=plant):
                reply = state_reply(plant)
                del reply["fault"]
                with self.assertRaisesRegex(bridge.BridgeError, "fault") as caught:
                    parse(reply, plant)
                self.assertEqual(caught.exception.exit_code, bridge.RUNTIME)

    def test_null_and_string_fault_remain_valid(self):
        for plant in ("axis", "so-arm101"):
            for fault in (None, "drive_fault"):
                with self.subTest(plant=plant, fault=fault):
                    reply = state_reply(plant)
                    reply["fault"] = fault
                    self.assertEqual(parse(reply, plant).fault, fault)

    def test_oversized_state_numbers_are_runtime_errors(self):
        for plant in ("axis", "so-arm101"):
            for field in ("applied", "measured"):
                for vector in ("position", "velocity"):
                    for value in (10**400, -10**400):
                        with self.subTest(plant=plant, field=field, vector=vector, value=value):
                            reply = state_reply(plant)
                            reply[field][vector][0] = value
                            with self.assertRaises(bridge.BridgeError) as caught:
                                parse(reply, plant)
                            self.assertEqual(caught.exception.exit_code, bridge.RUNTIME)

    def test_oversized_hello_limits_are_preflight_errors(self):
        for plant, (kernel, names) in bridge.EXPECTED_PLANTS.items():
            for limit in ("min", "max"):
                with self.subTest(plant=plant, limit=limit):
                    reply = {
                        "type": "hello", "protocol": bridge.PROTOCOL, "units": "SI",
                        "kernel": kernel, "profile": bridge.DEFAULT_PROFILES[plant],
                        "period_ns_supported": [1_000_000], "faults": [],
                        "joints": [{"name": name, "min": -1.0, "max": 1.0} for name in names],
                    }
                    reply["joints"][0][limit] = 10**400
                    with self.assertRaises(bridge.BridgeError) as caught:
                        bridge.validate_hello(reply, plant, reply["profile"], 1_000_000)
                    self.assertEqual(caught.exception.exit_code, bridge.PREFLIGHT)


class ArmCompletionTest(unittest.TestCase):
    def test_zero_node_is_not_completion_and_d09_starts_at_true_stop(self):
        # Script the existing stream seam, not a compiler-dependent OTG path.
        # The production scenario still runs command/apply and D09 accounting.
        stream = mock.Mock()
        backend = SimpleNamespace(JointStreamSim=lambda *args, **kwargs: stream)
        cycle = mock.Mock()
        for name in ("velocity_to_cycle", "acceleration_to_cycle", "jerk_to_cycle",
                     "velocity_to_si"):
            getattr(cycle, name).side_effect = lambda value: value
        joints = [bridge.Joint(name, -1.0, 1.0)
                  for name in bridge.EXPECTED_PLANTS["so-arm101"][1]]
        scenario = bridge.ArmScenario(backend, cycle, joints)
        stream.dropouts.return_value = 1

        def step(tick, completed, position=0.0, velocity=0.0, acceleration=0.0):
            stream.stopped.return_value = completed
            stream.setpoint_frame.return_value = {
                "positions": [position] * 6, "velocities": [velocity] * 6,
                "accelerations": [acceleration] * 6,
            }
            scenario.command(tick)
            state = bridge.PlantState((position,) * 6, (velocity,) * 6,
                                      "servo_overload" if tick == 0 else None, None, None)
            return scenario.apply(tick, state)

        # Repeated exact-zero nodes cannot start the post-fault countdown.
        for tick in range(4):
            self.assertFalse(step(tick, False)["stopped"])
            self.assertFalse(scenario.finished)
        self.assertFalse(step(4, False, position=0.1, velocity=0.25)["stopped"])
        self.assertFalse(step(5, False, position=0.2)["stopped"])
        # Both zero velocity and acceleration remain required, even with mode true.
        self.assertFalse(step(6, True, position=0.2, velocity=0.25)["stopped"])
        self.assertFalse(step(7, True, position=0.2, acceleration=0.5)["stopped"])
        self.assertTrue(step(8, True, position=0.2)["stopped"])
        self.assertFalse(scenario.finished)
        for tick in range(9, 108):  # 99 post-completion ticks, not yet 100
            self.assertTrue(step(tick, True, position=0.2)["stopped"])
            self.assertFalse(scenario.finished)
        self.assertTrue(step(108, True, position=0.2)["stopped"])
        self.assertTrue(scenario.finished)
        self.assertEqual(stream.push_frame.call_count, 1)  # no frames after fault


def _quintic_and_zvd_trajectories(target=0.2, move_ticks=60, total_ticks=600,
                                  design_hz=20.0, design_damping=0.05):
    direct = []
    for k in range(total_ticks):
        u = min(k / float(move_ticks), 1.0)
        direct.append(target * (10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5))
    root = math.sqrt(1.0 - design_damping * design_damping)
    gain = math.exp(-design_damping * math.pi / root)
    denom = (1.0 + gain) ** 2
    a1, a2, a3 = 1.0 / denom, 2.0 * gain / denom, (gain * gain) / denom
    half_period_ticks = round(500.0 / (design_hz * root))
    shaped = []
    for k in range(total_ticks):
        p1 = direct[k]
        p2 = direct[max(0, k - half_period_ticks)]
        p3 = direct[max(0, k - 2 * half_period_ticks)]
        shaped.append(a1 * p1 + a2 * p2 + a3 * p3)
    return direct, shaped


def _run_in_process_axis(argv, commands, period_ns=1_000_000):
    parser = fake_plant.build_parser()
    args = parser.parse_args(["--plant", "axis", *argv])
    plant = fake_plant.FakePlant(args)
    hello = plant.hello({
        "type": "hello", "protocol": bridge.PROTOCOL, "plant": "axis",
        "profile": "Servo", "period_ns": period_ns,
    })
    bridge.validate_hello(hello, "axis", "Servo", period_ns)
    plant.reset({"type": "reset", "positions": [0.0]})
    dt = period_ns * 1e-9
    measured = []
    for tick, pos in enumerate(commands):
        prev_cmd = commands[tick - 1] if tick > 0 else 0.0
        vel = (pos - prev_cmd) / dt
        reply = plant.step({
            "type": "step", "tick": tick, "period_ns": period_ns,
            "command": {"position": [pos], "velocity": [vel]},
        })
        state = bridge.parse_state(reply, tick, [pos], [vel], "axis")
        measured.append(state.measured_position[0])
    return plant, measured


def _settle_and_overshoot(measured, target=0.2, tol=0.002, hold_ticks=20):
    first_inside = 0
    peak = target
    for k, pos in enumerate(measured):
        if abs(pos - target) > tol:
            first_inside = k + 1
        if pos > peak:
            peak = pos
    confirmed = (first_inside + hold_ticks
                 if first_inside + hold_ticks < len(measured) else None)
    overshoot_pct = 100.0 * (peak - target) / target
    return confirmed, overshoot_pct


class ServoLoadPlantTest(unittest.TestCase):
    def test_default_first_order_and_echo_unchanged(self):
        _, first_order = _run_in_process_axis([], [0.2, 0.2, 0.2])
        self.assertAlmostEqual(first_order[0], 0.04, places=15)
        self.assertAlmostEqual(first_order[1], 0.072, places=15)
        self.assertAlmostEqual(first_order[2], 0.0976, places=15)

        _, echoed = _run_in_process_axis(["--echo"], [0.05, 0.125, 0.2])
        self.assertEqual([x.hex() for x in echoed],
                         [x.hex() for x in (0.05, 0.125, 0.2)])

    def test_servo_load_parameter_rejection(self):
        bad_argvs = [
            ["--dynamics", "servo_load", "--cmd-delay-ticks", "-1"],
            ["--dynamics", "servo_load", "--servo-hz", "0"],
            ["--dynamics", "servo_load", "--servo-hz", "-5"],
            ["--dynamics", "servo_load", "--servo-hz", "nan"],
            ["--dynamics", "servo_load", "--servo-damping", "-0.01"],
            ["--dynamics", "servo_load", "--load-inertia", "0"],
            ["--dynamics", "servo_load", "--load-stiffness", "-1"],
            ["--dynamics", "servo_load", "--load-friction", "-0.01"],
            ["--dynamics", "servo_load", "--load-gap", "-0.001"],
            ["--dynamics", "servo_load", "--encoder-counts-per-unit", "0"],
            ["--dynamics", "servo_load", "--echo"],
        ]
        for extra in bad_argvs:
            with self.subTest(extra=extra):
                parsed = fake_plant.build_parser().parse_args(["--plant", "axis", *extra])
                with self.assertRaises(ValueError):
                    fake_plant.FakePlant(parsed)
                stdin = StringIO('{"type":"bye"}\n')
                stdout = StringIO()
                stderr = StringIO()
                with mock.patch("sys.stdin", stdin), \
                     mock.patch("sys.stdout", stdout), \
                     mock.patch("sys.stderr", stderr):
                    rc = fake_plant.main(["--plant", "axis", *extra])
                self.assertEqual(rc, 2)
                self.assertEqual(stdout.getvalue(), "")
                self.assertIn("fake_plant:", stderr.getvalue())

    def test_servo_load_command_delay_quantization_and_lossless_echo(self):
        commands = [0.15 + 1e-16 * (k % 3) for k in range(30)]
        parser = fake_plant.build_parser()
        args = parser.parse_args([
            "--plant", "axis",
            "--dynamics", "servo_load",
            "--cmd-delay-ticks", "3",
            "--load-gap", "0.0",
            "--encoder-counts-per-unit", "1000.0",
        ])
        plant = fake_plant.FakePlant(args)
        plant.hello({
            "type": "hello", "protocol": bridge.PROTOCOL, "plant": "axis",
            "profile": "Servo", "period_ns": 1_000_000,
        })
        plant.reset({"type": "reset", "positions": [0.0]})
        measured = []
        motor_trace = []
        load_trace = []
        for tick, pos in enumerate(commands):
            prev_cmd = commands[tick - 1] if tick > 0 else 0.0
            vel = (pos - prev_cmd) / 0.001
            reply = plant.step({
                "type": "step", "tick": tick, "period_ns": 1_000_000,
                "command": {"position": [pos], "velocity": [vel]},
            })
            state = bridge.parse_state(reply, tick, [pos], [vel], "axis")
            measured.append(state.measured_position[0])
            motor_trace.append(plant.motor_position[0])
            load_trace.append(plant.load_position[0])

        # Ticks 0, 1, 2 see the initial FIFO value (0.0); physical motion begins at tick 3.
        self.assertEqual(motor_trace[:3], [0.0, 0.0, 0.0])
        self.assertEqual(load_trace[:3], [0.0, 0.0, 0.0])
        self.assertGreater(motor_trace[3], 0.0)
        self.assertGreater(load_trace[3], 0.0)
        # Sub-count motion at tick 3 stays quantized at 0.0, then steps in exact 1/1000 increments.
        self.assertEqual(measured[3], 0.0)
        self.assertGreater(measured[-1], 0.05)
        for pos in measured:
            scaled = pos * 1000.0
            self.assertAlmostEqual(scaled, round(scaled), places=9)

        # Reset clears command FIFO, motor pos/vel, and load pos/vel deterministically.
        plant.reset({"type": "reset", "positions": [0.0]})
        replayed = []
        for tick, pos in enumerate(commands):
            prev_cmd = commands[tick - 1] if tick > 0 else 0.0
            vel = (pos - prev_cmd) / 0.001
            reply = plant.step({
                "type": "step", "tick": tick, "period_ns": 1_000_000,
                "command": {"position": [pos], "velocity": [vel]},
            })
            # Lossless bit-exact echo in applied (D06).
            self.assertEqual(reply["applied"]["position"][0].hex(), pos.hex())
            self.assertEqual(reply["applied"]["velocity"][0].hex(), vel.hex())
            replayed.append(reply["measured"]["position"][0])
        self.assertEqual([x.hex() for x in measured], [x.hex() for x in replayed])

    def test_servo_load_ab_ranking_reversal_under_modal_mismatch(self):
        direct, shaped = _quintic_and_zvd_trajectories(total_ticks=1200)
        common = [
            "--dynamics", "servo_load",
            "--cmd-delay-ticks", "1",
            "--servo-damping", "0.05",
            "--load-inertia", "0.001",
            "--load-stiffness", "250.0",
            "--load-friction", "0.12",
            "--load-gap", "0.0005",
            "--encoder-counts-per-unit", "8192.0",
        ]
        # At design modal frequency (20 Hz), ZVD-shaped B suppresses overshoot and settles faster.
        _, meas_a_20 = _run_in_process_axis([*common, "--servo-hz", "20.0"], direct)
        _, meas_b_20 = _run_in_process_axis([*common, "--servo-hz", "20.0"], shaped)
        confirm_a_20, os_a_20 = _settle_and_overshoot(meas_a_20)
        confirm_b_20, os_b_20 = _settle_and_overshoot(meas_b_20)
        self.assertIsNotNone(confirm_a_20)
        self.assertIsNotNone(confirm_b_20)
        self.assertLess(confirm_b_20, confirm_a_20)
        self.assertLess(os_b_20, os_a_20)

        # Under severe high-frequency modal mismatch (40 Hz = 2x design mode),
        # 25 ms ZVD impulses reinforce 40 Hz: B's overshoot surges >10x over design
        # and direct A settles strictly earlier than shaped B (ranking reversal).
        _, meas_a_hi = _run_in_process_axis([*common, "--servo-hz", "40.0"], direct)
        _, meas_b_hi = _run_in_process_axis([*common, "--servo-hz", "40.0"], shaped)
        confirm_a_hi, _ = _settle_and_overshoot(meas_a_hi)
        confirm_b_hi, os_b_hi = _settle_and_overshoot(meas_b_hi)
        self.assertIsNotNone(confirm_a_hi)
        self.assertIsNotNone(confirm_b_hi)
        self.assertLess(confirm_a_hi, confirm_b_hi)
        self.assertGreater(os_b_hi, 5.0 * os_b_20)

    def test_fake_plant_enforces_negotiated_period_before_mutation(self):
        parser = fake_plant.build_parser()
        for mode in ("first_order", "servo_load"):
            for period_ns in (500_000, 1_000_000):
                with self.subTest(mode=mode, period_ns=period_ns):
                    args = parser.parse_args(["--plant", "axis", "--dynamics", mode])
                    plant = fake_plant.FakePlant(args)
                    control = fake_plant.FakePlant(args)
                    hello = {"type": "hello", "protocol": bridge.PROTOCOL,
                             "plant": "axis", "profile": "Servo", "period_ns": period_ns}
                    step = {"type": "step", "tick": 0, "period_ns": period_ns,
                            "command": {"position": [0.1], "velocity": [0.0]}}
                    with self.assertRaises(ValueError):
                        plant.step(step)
                    for bad in (True, 0, -1, 500_000.0, "1000000", 10_000_000):
                        with self.assertRaises(ValueError):
                            plant.hello(dict(hello, period_ns=bad))
                    for instance in (plant, control):
                        instance.hello(hello)
                        instance.reset({"type": "reset", "positions": [0.0]})
                    other = 500_000 if period_ns == 1_000_000 else 1_000_000
                    for bad in (other, 10_000_000, True, 0, period_ns * 1.0):
                        with self.assertRaises(ValueError):
                            plant.step(dict(step, period_ns=bad, inject="encoder_loss"))
                    # A rejected step must not change the plant or inject a fault.
                    self.assertEqual(plant.step(step), control.step(step))
                    # Retain the existing in-process convenience: omitted period uses hello.
                    fallback = dict(step, tick=1)
                    fallback.pop("period_ns")
                    self.assertEqual(plant.step(fallback), control.step(dict(step, tick=1)))

    def test_servo_load_rejects_non_positive_or_invalid_period(self):
        parser = fake_plant.build_parser()
        args = parser.parse_args(["--plant", "axis", "--dynamics", "servo_load"])

        # Direct step without prior hello (period_s == 0.0) must be rejected.
        plant = fake_plant.FakePlant(args)
        plant.reset({"type": "reset", "positions": [0.0]})
        with self.assertRaises(ValueError):
            plant.step({
                "type": "step", "tick": 0,
                "command": {"position": [0.1], "velocity": [0.0]},
            })

        # Non-positive period_ns in hello or step must be rejected.
        for bad_period_ns in (0, -1_000_000, True):
            with self.subTest(bad_period_ns=bad_period_ns):
                plant = fake_plant.FakePlant(args)
                plant.hello({
                    "type": "hello", "protocol": bridge.PROTOCOL, "plant": "axis",
                    "profile": "Servo", "period_ns": 1_000_000,
                })
                plant.reset({"type": "reset", "positions": [0.0]})
                with self.assertRaises(ValueError):
                    plant.step({
                        "type": "step", "tick": 0, "period_ns": bad_period_ns,
                        "command": {"position": [0.1], "velocity": [0.0]},
                    })

        # Direct _step_servo_load guard rejects <= 0, NaN, Inf, and bool.
        for bad_period_s in (0.0, -0.001, math.nan, math.inf, -math.inf, True):
            with self.subTest(bad_period_s=bad_period_s):
                plant = fake_plant.FakePlant(args)
                with self.assertRaises(ValueError):
                    plant._step_servo_load([0.1], bad_period_s)


if __name__ == "__main__":
    unittest.main()
