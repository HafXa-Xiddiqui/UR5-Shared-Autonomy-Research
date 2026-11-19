"""Offline assertions of UR status semantics; not an ROS integration test."""
from pathlib import Path
src = (Path(__file__).resolve().parents[1] / 'ur5_real_return_start' / 'main.py').read_text()
assert "latched_status_qos = QoSProfile(depth=1" in src
assert "durability=DurabilityPolicy.TRANSIENT_LOCAL" in src
assert "self.program_callback, latched_status_qos" in src
assert "self.safety_callback, latched_status_qos" in src
assert "self.count_publishers('/io_and_status_controller/safety_mode')" in src
assert "self.count_publishers('/io_and_status_controller/robot_program_running')" in src
assert "self.safety_mode != SafetyMode.NORMAL" in src
assert "self.program_running is not True" in src
assert 'time.monotonic()-self.safety_time > 2.0' not in src
assert 'time.monotonic()-self.program_time > 2.0' not in src
print('PASS: latched UR status subscriptions and refusal checks')
