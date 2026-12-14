#!/usr/bin/env python3
"""Run a bench-test plan on PX4 motors over UDP MAVLink using MAV_CMD_ACTUATOR_TEST.

See: https://mavlink.io/en/messages/common.html#MAV_CMD_ACTUATOR_TEST

A test plan is a YAML list of entries, each a `generator` name plus that
generator's own params as flat keys alongside it. `generator` names one of
the step-list builders in sequences.py (single, sweep, ramp, simultaneous,
roll, pitch, ...) - see that module for each one's params. Each generator
expands into one or more Steps - a Step is just `{motor: value, ...}` held
for a duration - and this module runs the flattened list of Steps over a
single MAVLink connection, stopping each step's motors before moving to the
next.

Usage:

python3 applications/production_tests/thrust/motors/motor_commands.py --spec-file applications/production_tests/thrust/motors/plans/example.yaml

python3 applications/production_tests/thrust/motors/motor_commands.py --spec '[{generator: single, motor: 3, value: 0.1, duration: 2.0}]'

This module is imported by main.py (on the host) only indirectly,
through one blocking SSH call that runs this CLI on the remote Jetson.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path
from typing import Any, cast

import yaml
from pymavlink import mavutil

from sequences import Step, build_from_spec

sys.path.insert(0, str(Path(__file__).parents[4] / "shared"))
sys.path.insert(0, str(Path(__file__).parents[4] / "shared" / "cdds_mavlink"))

from cdds_mavlink.helper_functions import start_gcs_heartbeat  # noqa: E402 (needs sys.path set up first)
from server_interfaces.config import MAVLINK_UDP_PORT  # noqa: E402 (needs sys.path set up first)
from utils.colors import color  # noqa: E402 (needs sys.path set up first)
from utils.logging_utils import get_logger  # noqa: E402 (needs sys.path set up first)

# Not exposed by pymavlink's shipped dialects (checked up to 2.4.49); values are
# from mavlink/message_definitions/v1.0/common.xml.
MAV_CMD_ACTUATOR_TEST = 310
MAV_RESULT_CANCELLED = 6

MOTOR_VALUE_RANGE = (-1.0, 1.0)
STEP_DURATION_RANGE = (0.0, 3.0)  # exclusive lower bound

RESULT_NAMES = {
    mavutil.mavlink.MAV_RESULT_ACCEPTED: "ACCEPTED",
    mavutil.mavlink.MAV_RESULT_TEMPORARILY_REJECTED: "TEMPORARILY_REJECTED",
    mavutil.mavlink.MAV_RESULT_DENIED: "DENIED",
    mavutil.mavlink.MAV_RESULT_UNSUPPORTED: "UNSUPPORTED",
    mavutil.mavlink.MAV_RESULT_FAILED: "FAILED",
    mavutil.mavlink.MAV_RESULT_IN_PROGRESS: "IN_PROGRESS",
    MAV_RESULT_CANCELLED: "CANCELLED",
}

_logger = get_logger("motor_commands", log_to_stderr=True)


def validate_step(step: Step) -> None:
    """Raise ValueError if a step's motors or numeric args are outside the safe bench-test range."""
    for motor, value in step.motor_values.items():
        if not 1 <= motor <= 16:
            raise ValueError(f"motor must be between 1 and 16 (got {motor})")

        if not MOTOR_VALUE_RANGE[0] <= value <= MOTOR_VALUE_RANGE[1]:
            raise ValueError(f"motor {motor}: value must be between -1.0 and 1.0 (got {value})")

    if not STEP_DURATION_RANGE[0] < step.duration <= STEP_DURATION_RANGE[1]:
        raise ValueError(f"duration must be greater than 0 and at most 3 seconds (got {step.duration})")


def wait_for_ack(connection: mavutil.mavfile, command: int, timeout: float = 3.0) -> bool:
    while True:
        ack = connection.recv_match(type="COMMAND_ACK", blocking=True, timeout=timeout)

        if ack is None:
            _logger.error(color.red("No COMMAND_ACK received."))
            return False

        if ack.command != command:
            continue

        result_name = RESULT_NAMES.get(ack.result, f"UNKNOWN ({ack.result})")
        _logger.info(f"PX4 response: {result_name}")

        return ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED


def send_actuator_test(connection: mavutil.mavfile, motor_number: int, value: float, timeout: float) -> int:
    """Command one motor's output. `timeout` is PX4's own safety net: it auto-restores the previous output after that many seconds if nothing overrides it first."""
    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        MAV_CMD_ACTUATOR_TEST,
        0,  # Confirmation
        value,  # param1: -1..1 normalized output. 0 = idle spin, NOT stopped. NaN = disarm/stop.
        timeout,  # param2: seconds until PX4 auto-restores the previous output
        0.0,  # param3: reserved
        0.0,  # param4: reserved
        motor_number,  # param5: ACTUATOR_OUTPUT_FUNCTION_MOTORx == motor_number for x in 1..16
        0.0,  # param6: reserved
        0.0,  # param7: reserved
    )
    return MAV_CMD_ACTUATOR_TEST


def stop_motor(connection: mavutil.mavfile, motor_number: int) -> None:
    """Disarm one motor immediately (NaN == stop, per MAV_CMD_ACTUATOR_TEST spec)."""
    send_actuator_test(connection, motor_number, value=math.nan, timeout=0.0)


def hold_step(connection: mavutil.mavfile, step: Step, *, deadline: float) -> bool:
    """Send the motor commands and wait until the scheduled step end."""
    description = ", ".join(f"motor {motor}={value:.3f}" for motor, value in step.motor_values.items())
    _logger.info(f"{description} for {step.duration:.1f}s")

    if time.monotonic() >= deadline:
        _logger.error("Step deadline passed before sending commands.")
        return False

    commands = [
        send_actuator_test(connection, motor, value, timeout=step.duration)
        for motor, value in step.motor_values.items()
    ]

    if not all(wait_for_ack(connection, command) for command in commands):
        return False

    remaining = deadline - time.monotonic()
    if remaining <= 0:
        _logger.error(f"Step deadline missed by {-remaining * 1000:.1f} ms.")
        return False

    time.sleep(remaining)
    return True


def run_sequence(connection: mavutil.mavfile, steps: list[Step]) -> bool:
    """Run each step against one monotonic clock and stop its motors at the end."""
    start = time.monotonic()
    elapsed = 0.0
    for index, step in enumerate(steps, start=1):
        elapsed += step.duration
        deadline = start + elapsed
        _logger.info(color.blue(f"--- Step {index}/{len(steps)} ---"))

        try:
            accepted = hold_step(connection, step, deadline=deadline)
        finally:
            for motor in step.motor_values:
                stop_motor(connection, motor)

        if not accepted:
            return False
    return True


def connect(port: int) -> mavutil.mavfile | None:
    """Open the PX4 MAVLink UDP link, wait for a heartbeat, and refuse if armed."""
    connection_string = f"udpin:0.0.0.0:{port}"
    _logger.info(f"Listening for PX4 MAVLink on {connection_string}...")

    # udpin: always yields a mavudp, a mavfile subclass; pyright's stub return type is a
    # broader union (including non-mavfile readers like CSVReader) that it can't narrow here.
    connection = cast(
        mavutil.mavfile,
        mavutil.mavlink_connection(
            connection_string,
            source_system=245,
            source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
        ),
    )

    heartbeat = connection.wait_heartbeat(timeout=10)

    if heartbeat is None:
        _logger.error(color.red(f"No PX4 heartbeat received on UDP port {port}."))
        return None

    _logger.info(f"Heartbeat received from system {connection.target_system}, component {connection.target_component}")

    is_armed = bool(heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    if is_armed:
        _logger.error(color.red("Refusing motor test because the vehicle is armed."))
        return None

    return connection


def load_spec(spec: str | None, spec_file: str | None) -> list[dict[str, Any]]:
    raw = Path(spec_file).read_text() if spec_file is not None else spec

    if raw is None:
        raise ValueError("Either --spec or --spec-file must be provided.")

    parsed = yaml.safe_load(raw)

    if not isinstance(parsed, list) or not parsed:
        raise ValueError("Test plan must be a non-empty YAML list of {generator, args} entries.")

    return parsed


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)

    parser.add_argument(
        "--port",
        type=int,
        default=MAVLINK_UDP_PORT,
        help=f"Local UDP port receiving MAVLink. Default: {MAVLINK_UDP_PORT}",
    )

    spec_group = parser.add_mutually_exclusive_group(required=True)
    spec_group.add_argument("--spec", help="Test plan as a YAML string")
    spec_group.add_argument("--spec-file", help="Path to a YAML file holding the test plan")

    return parser.parse_args()


def main() -> int:
    args = parse_args()

    try:
        steps = build_from_spec(load_spec(args.spec, args.spec_file))

        for step in steps:
            validate_step(step)

    except (ValueError, KeyError, yaml.YAMLError, OSError) as error:
        _logger.error(color.red(f"Invalid test plan: {error}"))
        return 1

    connection = connect(args.port)

    if connection is None:
        return 1

    try:
        with start_gcs_heartbeat(connection):
            if not run_sequence(connection, steps):
                return 1

        _logger.info(color.green("Test plan complete."))
        return 0

    except KeyboardInterrupt:
        _logger.warning("Interrupted.")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
