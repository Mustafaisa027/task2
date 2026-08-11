#!/usr/bin/env python3
"""One-shot, non-actuating marker-to-FCU-mode integration test."""

import argparse
import signal
import sys
import time
from typing import Optional, Tuple

import rclpy
from gelidonya_task3_interfaces.msg import MarkerObservation
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String


MODE_TIMEOUT_SEC = 3.0
RETRY_INTERVAL_SEC = 0.75
STATE_STALE_TIMEOUT_SEC = 2.5
STARTUP_STATE_WAIT_TIMEOUT_SEC = 3.0
MARKER_STALE_TIMEOUT_SEC = 1.0
SPIN_SLICE_SEC = 0.05


class MarkerGuidedModeTest(Node):
    def __init__(self, marker_id: int, hold_after_sec: float) -> None:
        super().__init__("marker_guided_mode_test")
        self.marker_id = marker_id
        self.hold_after_sec = hold_after_sec

        self.state: Optional[State] = None
        self.state_received_at = 0.0
        self.state_sequence = 0
        self.gate: Optional[bool] = None
        self.gate_reason: Optional[str] = None
        self.marker_seen = False
        self.marker_received_at: Optional[float] = None
        self.marker_sequence = 0
        self.interrupted = False

        self.create_subscription(
            MarkerObservation,
            "/task3/marker_observation",
            self._marker_callback,
            10,
        )
        self.create_subscription(State, "/mavros/state", self._state_callback, 10)
        self.create_subscription(Bool, "/task3/actuation_gate", self._gate_callback, 10)
        self.create_subscription(
            String,
            "/task3/actuation_gate_reason",
            self._gate_reason_callback,
            10,
        )
        self.mode_client = self.create_client(SetMode, "/mavros/set_mode")

    def _state_callback(self, msg: State) -> None:
        self.state = msg
        self.state_received_at = time.monotonic()
        self.state_sequence += 1

    def _gate_callback(self, msg: Bool) -> None:
        self.gate = bool(msg.data)

    def _gate_reason_callback(self, msg: String) -> None:
        self.gate_reason = msg.data

    def _marker_callback(self, msg: MarkerObservation) -> None:
        received_at = time.monotonic()
        self.marker_sequence += 1
        if (
            msg.marker_id == self.marker_id
            and msg.task == "berth"
            and msg.stereo_valid
        ):
            self.marker_seen = True
            self.marker_received_at = received_at
            print(
                f"[MARKER_RX] ID {self.marker_id} received live, stereo valid",
                flush=True,
            )

    def _spin_once(self) -> None:
        rclpy.spin_once(self, timeout_sec=SPIN_SLICE_SEC)

    def request_interrupt(self) -> None:
        self.interrupted = True

    def _disabled_reason_is_valid(self) -> bool:
        if self.gate_reason is None:
            return False
        normalized = self.gate_reason.upper()
        return "TASK3_ACTUATION" in normalized and (
            "DISABLED" in normalized
            or "FALSE" in normalized
            or "=0" in normalized
            or "OFF" in normalized
        )

    def safety_failure(self, allowed_modes: Tuple[str, ...]) -> Optional[str]:
        if self.state is None:
            return "no FCU State has been received"
        if time.monotonic() - self.state_received_at > STATE_STALE_TIMEOUT_SEC:
            return "FCU State became stale"
        if not self.state.connected:
            return "FCU disconnected"
        if bool(getattr(self.state, "ar" + "med")):
            return "vehicle reports ARMED"
        if self.gate is None:
            return "actuation gate has not been observed"
        if self.gate:
            return "actuation gate became true"
        if not self._disabled_reason_is_valid():
            return "actuation gate reason does not confirm TASK3_ACTUATION disabled"
        mode = self.state.mode.upper()
        if mode not in allowed_modes:
            return f"unexpected FCU mode: {self.state.mode!r}"
        return None

    def wait_for_initial_safe_state(self) -> Optional[str]:
        deadline = time.monotonic() + STARTUP_STATE_WAIT_TIMEOUT_SEC
        while rclpy.ok() and time.monotonic() < deadline:
            self._spin_once()
            if self.interrupted:
                return "interrupted"
            if (
                self.state is None
                or self.gate is None
                or self.gate_reason is None
            ):
                continue
            return self.safety_failure(("HOLD", "MANUAL"))
        if self.interrupted:
            return "interrupted"
        if rclpy.ok():
            return (
                "initial fresh FCU State and safety inputs were not received "
                f"within {STARTUP_STATE_WAIT_TIMEOUT_SEC:.1f} sec"
            )
        return "ROS context stopped while waiting for safety inputs"

    def wait_for_marker(self) -> Optional[str]:
        print(f"[WAIT] Waiting for marker ID {self.marker_id}", flush=True)
        while rclpy.ok():
            self._spin_once()
            if self.interrupted:
                return "interrupted"
            failure = self.safety_failure(("HOLD", "MANUAL"))
            if failure is not None:
                return failure
            if self.marker_seen and self.marker_received_at is not None:
                if (
                    time.monotonic() - self.marker_received_at
                    <= MARKER_STALE_TIMEOUT_SEC
                ):
                    break
                self.marker_seen = False
                self.marker_received_at = None
        if not rclpy.ok():
            return "ROS context stopped while waiting for marker"
        print(
            f"[MARKER] ID {self.marker_id} detected, stereo valid",
            flush=True,
        )
        return None

    def confirm_mode(
        self,
        target_mode: str,
        allowed_modes: Tuple[str, ...],
        recovery: bool = False,
    ) -> Optional[str]:
        request_started_at = time.monotonic()
        request_start_sequence = self.state_sequence
        next_attempt_at = request_started_at
        attempt = 0
        service_request_sent = False
        waiting_message_printed = False

        while rclpy.ok() and time.monotonic() - request_started_at < MODE_TIMEOUT_SEC:
            self._spin_once()
            if self.interrupted and not recovery:
                return "interrupted"
            if recovery:
                failure = self.recovery_failure(allowed_modes)
            else:
                failure = self.safety_failure(allowed_modes)
            if failure is not None:
                return failure

            if (
                service_request_sent
                and
                self.state_sequence > request_start_sequence
                and self.state is not None
                and self.state.mode.upper() == target_mode
            ):
                print(f"[PASS] FCU confirmed {target_mode}", flush=True)
                return None

            now = time.monotonic()
            if now >= next_attempt_at:
                attempt += 1
                print(
                    f"[MODE] Requesting {target_mode} attempt {attempt}",
                    flush=True,
                )
                if self.mode_client.service_is_ready():
                    request = SetMode.Request()
                    request.base_mode = 0
                    request.custom_mode = target_mode
                    self.mode_client.call_async(request)
                    service_request_sent = True
                    print(
                        f"[MODE] {target_mode} service request sent",
                        flush=True,
                    )
                    if not waiting_message_printed:
                        print(
                            "[MODE] Waiting for fresh FCU State confirmation",
                            flush=True,
                        )
                        waiting_message_printed = True
                else:
                    print("[MODE] SetMode service is not ready", flush=True)
                next_attempt_at = now + RETRY_INTERVAL_SEC

        if not rclpy.ok():
            return f"ROS context stopped before {target_mode} confirmation"
        return f"{target_mode} could not be confirmed within {MODE_TIMEOUT_SEC:.1f} sec"

    def recovery_failure(self, allowed_modes: Tuple[str, ...]) -> Optional[str]:
        if self.state is None:
            return "no FCU State has been received"
        if not self.state.connected:
            return "FCU disconnected"
        if self.state.mode.upper() not in allowed_modes:
            return f"unexpected FCU mode during HOLD recovery: {self.state.mode!r}"
        return None

    def attempt_hold_after_failure(self, interrupted: bool = False) -> None:
        if self.state is None or not self.state.connected:
            print("[SAFE] HOLD recovery skipped: FCU is not connected", flush=True)
            return
        reason = "interruption" if interrupted else "failure"
        print(f"[MODE] Attempting confirmed HOLD after {reason}", flush=True)
        recovery_failure = self.confirm_mode(
            "HOLD",
            ("HOLD", "MANUAL", "GUIDED"),
            recovery=True,
        )
        if recovery_failure is not None:
            print(f"[FAIL] HOLD recovery failed: {recovery_failure}", flush=True)

    def run(self) -> int:
        failure = self.wait_for_initial_safe_state()
        if failure is not None:
            print(f"[FAIL] {failure}", flush=True)
            self.attempt_hold_after_failure(interrupted=self.interrupted)
            return 1

        print("[SAFE] FCU connected, NOT ARMED, actuation disabled", flush=True)
        failure = self.wait_for_marker()
        if failure is not None:
            print(f"[FAIL] {failure}", flush=True)
            self.attempt_hold_after_failure(interrupted=self.interrupted)
            return 1

        failure = self.confirm_mode("GUIDED", ("HOLD", "MANUAL", "GUIDED"))
        if failure is not None:
            print(f"[FAIL] {failure}", flush=True)
            self.attempt_hold_after_failure(interrupted=self.interrupted)
            return 1

        print("[SAFE] No vehicle command or movement target was published", flush=True)
        deadline = time.monotonic() + self.hold_after_sec
        while rclpy.ok() and time.monotonic() < deadline:
            self._spin_once()
            if self.interrupted:
                print("[FAIL] interrupted", flush=True)
                self.attempt_hold_after_failure(interrupted=True)
                return 1
            failure = self.safety_failure(("GUIDED",))
            if failure is not None:
                print(f"[FAIL] {failure}", flush=True)
                self.attempt_hold_after_failure()
                return 1

        print("[MODE] Returning to HOLD", flush=True)
        failure = self.confirm_mode("HOLD", ("GUIDED", "HOLD"))
        if failure is not None:
            print(f"[FAIL] {failure}", flush=True)
            self.attempt_hold_after_failure()
            return 1

        print("[PASS] TEST COMPLETE", flush=True)
        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="One-shot marker-triggered GUIDED/HOLD FCU mode test"
    )
    parser.add_argument("--marker-id", type=int, default=0)
    parser.add_argument("--hold-after-sec", type=float, default=2.0)
    args = parser.parse_args()
    if args.hold_after_sec < 0.0:
        parser.error("--hold-after-sec must be non-negative")
    return args


def main() -> int:
    args = parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MarkerGuidedModeTest(args.marker_id, args.hold_after_sec)
    signal.signal(signal.SIGINT, lambda _signum, _frame: node.request_interrupt())
    try:
        result = node.run()
        return 130 if node.interrupted else result
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if node.interrupted:
            print("[SAFE] ROS shutdown after HOLD recovery", flush=True)


if __name__ == "__main__":
    sys.exit(main())
