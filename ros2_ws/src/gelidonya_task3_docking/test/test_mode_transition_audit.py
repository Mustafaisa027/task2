from pathlib import Path
from types import SimpleNamespace

import pytest

from gelidonya_task3_docking.docking_node import DockingNode
from gelidonya_task3_docking.production_safety import ModeTransitionHandshake
from gelidonya_task3_docking.rover_interface import RoverSafety, RoverStatus
from gelidonya_task3_docking.run_recording import CORE_TOPICS
from gelidonya_task3_docking.state_machine import StateMachine, Task31, Task32
from gelidonya_task3_docking.task_sequence_supervisor import SequenceState


PACKAGE = Path(__file__).parents[1]


class FakeRover:
    def __init__(self, mode='AUTO', stamp=0.0):
        self.status = RoverStatus(True, True, mode)
        self.last_state_time = stamp
        self.requests = []
        self.commands = []
        self.releases = []
        self.expected = None
        self.authority = False

    def request_mode(self, mode):
        self.requests.append(mode)
        return True

    def command(self, vx, yaw):
        self.commands.append((vx, yaw))
        return True

    def release_authority(self, inter_task=False):
        self.authority = False
        self.releases.append(inter_task)

    def expect_mode(self, mode):
        self.expected = mode

    def acquire_guided_authority(self):
        self.authority = True


class FakeSequence:
    def __init__(self):
        self.failures = []

    def mission_failure(self, reason):
        self.failures.append(reason)


def node_fixture(task='31', mode='AUTO'):
    node = object.__new__(DockingNode)
    node.mode_handshake = ModeTransitionHandshake(3.0, 0.75)
    node.rover = FakeRover(mode)
    node.sequence = FakeSequence()
    node.sm = StateMachine(task)
    node.mode = task
    node.mode_result_handled = False
    node.failsafe_latched = False
    node._clock = 0.0
    node.now = lambda: node._clock
    return node


@pytest.mark.parametrize('boot_mode', ('HOLD', 'MANUAL', 'AUTO', 'GUIDED'))
def test_boot_mode_never_creates_request_or_restores_authority(boot_mode):
    node = node_fixture(mode=boot_mode)
    assert node._mode_tick(0.0, True) == 'idle'
    assert node.rover.requests == []
    assert not node.rover.authority


def test_guided_requires_new_live_state_after_request_before_authority():
    node = node_fixture()
    node.sm.step31('ready', 0.0); node.sm.step31('trigger', 0.0)
    node._clock = 1.0; node._begin_mode('GUIDED', 'TASK31_GUIDED')
    assert node._mode_tick(1.0, True) == 'request'
    assert node.rover.requests == ['GUIDED'] and not node.rover.authority
    # Service acceptance is deliberately absent from the success contract.
    assert node._mode_tick(1.2, True) == 'waiting' and not node.rover.authority
    node.rover.status = RoverStatus(True, True, 'GUIDED'); node.rover.last_state_time = 1.3
    assert node._mode_tick(1.3, True) == 'confirmed'
    assert node.rover.authority and node.sm.state == Task31.ACQUIRE_BERTH


def test_stale_or_disconnected_matching_state_cannot_confirm():
    node = node_fixture(mode='GUIDED')
    node._clock = 1.0; node._begin_mode('GUIDED', 'TASK31_GUIDED')
    node.rover.last_state_time = 0.5
    assert node._mode_tick(1.1, False) == 'request'
    assert not node.rover.authority


@pytest.mark.parametrize('requested,purpose', (
    ('GUIDED', 'TASK31_GUIDED'), ('GUIDED', 'TASK32_GUIDED'),
    ('AUTO', 'GPS9_AUTO'), ('AUTO', 'GPS12_AUTO')))
def test_primary_timeout_chains_into_confirmed_hold(requested, purpose):
    task = '31' if purpose in ('TASK31_GUIDED', 'GPS9_AUTO') else '32'
    node = node_fixture(task, 'AUTO' if requested == 'GUIDED' else 'GUIDED')
    node._clock = 1.0; node._begin_mode(requested, purpose)
    node._clock = 4.0
    assert node._mode_tick(4.0, True) == 'request_hold'
    assert node.failsafe_latched and node.mode_handshake.requested == 'HOLD'
    assert node.mode_handshake.purpose == f'{purpose}_TIMEOUT_HOLD'
    assert node.rover.commands[-1] == (0.0, 0.0)
    node._clock = 4.1
    assert node._mode_tick(4.1, True) == 'request'
    assert node.rover.requests[-1] == 'HOLD'
    node.rover.status = RoverStatus(True, True, 'HOLD'); node.rover.last_state_time = 4.2
    assert node._mode_tick(4.2, True) == 'confirmed'
    assert node.rover.releases


def test_hold_timeout_revokes_authority_and_stays_failed():
    node = node_fixture(mode='GUIDED'); node.rover.authority = True
    node._clock = 1.0; node._begin_mode('HOLD', 'TARGET_LOSS_HOLD')
    node._clock = 4.0
    assert node._mode_tick(4.0, True) == 'timeout'
    assert node.failsafe_latched and not node.rover.authority
    assert node.mode_handshake.timed_out


@pytest.mark.parametrize('task,purpose,waiting,success', (
    ('31', 'GPS9_AUTO', Task31.RESUME_AUTO, Task31.WAIT_WP9),
    ('32', 'GPS12_AUTO', Task32.RESUME_AUTO, Task32.WAIT_WP12)))
def test_auto_success_requires_exact_fresh_state(task, purpose, waiting, success):
    node = node_fixture(task, 'GUIDED'); node.sm.set(waiting, 0.0)
    node._clock = 1.0; node._begin_mode('AUTO', purpose)
    assert node._mode_tick(1.0, True) == 'request'
    assert node.sm.state == waiting
    node.rover.status = RoverStatus(True, True, 'AUTO'); node.rover.last_state_time = 1.2
    assert node._mode_tick(1.2, True) == 'confirmed'
    assert node.sm.state == success and node.rover.releases[-1] is True


def test_repeated_confirmed_callbacks_do_not_repeat_transition_effects():
    node = node_fixture('31', 'AUTO'); node.sm.set(Task31.RESUME_AUTO, 0.0)
    node._clock = 1.0; node._begin_mode('AUTO', 'GPS9_AUTO')
    node.rover.last_state_time = 1.1
    node._mode_tick(1.1, True); release_count = len(node.rover.releases)
    node.rover.last_state_time = 1.2; node._mode_tick(1.2, True)
    assert len(node.rover.releases) == release_count


class FakeMission:
    def __init__(self):
        self.last_success = None
        self.last_reason = ''
        self.prepared = []

    def set_current_role(self, snapshot, role, generation):
        self.prepared.append((role, generation))
        return True


@pytest.mark.parametrize('task,role,purpose,waiting', (
    ('31', 'GPS9', 'GPS9_AUTO', Task31.RESUME_AUTO),
    ('32', 'GPS12', 'GPS12_AUTO', Task32.RESUME_AUTO)))
def test_set_current_success_is_required_before_auto_handshake(task, role, purpose, waiting):
    node = node_fixture(task, 'GUIDED'); node.sm.set(waiting, 0.0)
    node.mission_source = 'test'; node.refresh = None
    node.snapshot = SimpleNamespace(valid=True, generation=7,
        roles={role: SimpleNamespace(seq=9 if task == '31' else 12)})
    node.mission = FakeMission(); node.prepared_seq = None
    node.pending_auto = (role, purpose); node.pending_auto_started = 0.0
    node.effective_actuation = True
    node.get_parameter = lambda name: SimpleNamespace(value=4.0)
    node._clock = 1.0; node._pending_auto_tick(1.0)
    assert node.mission.prepared == [(role, 7)]
    assert node.mode_handshake.requested == 'none'
    node.mission.last_success = True; node._clock = 1.1; node._pending_auto_tick(1.1)
    assert node.mode_handshake.requested == 'AUTO'
    assert node.rover.requests == []  # request occurs only through _mode_tick


@pytest.mark.parametrize('task,role,purpose,waiting', (
    ('31', 'GPS9', 'GPS9_AUTO', Task31.RESUME_AUTO),
    ('32', 'GPS12', 'GPS12_AUTO', Task32.RESUME_AUTO)))
def test_failed_set_current_never_requests_auto(task, role, purpose, waiting):
    node = node_fixture(task, 'GUIDED'); node.sm.set(waiting, 0.0)
    node.mission_source = 'test'; node.refresh = None
    node.snapshot = SimpleNamespace(valid=True, generation=3,
        roles={role: SimpleNamespace(seq=9 if task == '31' else 12)})
    node.mission = FakeMission(); node.prepared_seq = None
    node.pending_auto = (role, purpose); node.pending_auto_started = 0.0
    node.effective_actuation = True
    node.get_parameter = lambda name: SimpleNamespace(value=4.0)
    node._pending_auto_tick(1.0); node.mission.last_success = False
    node._pending_auto_tick(2.0)
    assert node.mode_handshake.requested == 'none' and node.rover.requests == []


@pytest.mark.parametrize('task,purpose,waiting,success', (
    ('31', 'GPS9_HOLD', Task31.WAIT_WP9, Task31.COMPLETE),
    ('32', 'GPS12_HOLD', Task32.WAIT_WP12, Task32.COMPLETE)))
def test_waypoint_hold_requires_exact_fresh_confirmation(task, purpose, waiting, success):
    node = node_fixture(task, 'AUTO'); node.sm.set(waiting, 0.0)
    node._clock = 1.0; node._begin_mode('HOLD', purpose)
    assert node._mode_tick(1.0, True) == 'request'
    assert node.sm.state == waiting
    node.rover.status = RoverStatus(True, True, 'HOLD'); node.rover.last_state_time = 1.2
    assert node._mode_tick(1.2, True) == 'confirmed'
    assert node.sm.state == success and node.rover.releases[-1] is True


def test_manual_or_any_unexpected_mode_revokes_active_guided_authority():
    for mode in ('MANUAL', 'AUTO', 'HOLD', 'LOITER'):
        safety = RoverSafety(True); safety.acquire()
        safety.update_mode(RoverStatus(True, True, mode))
        assert safety.manual and not safety.authority
        assert not safety.may_publish(RoverStatus(True, True, mode))


def test_only_one_production_raw_mode_request_owner():
    sources = {path.name: path.read_text() for path in
               (PACKAGE / 'gelidonya_task3_docking').glob('*.py')}
    call_sites = [(name, line) for name, text in sources.items()
                  for line in text.splitlines() if '.request_mode(' in line]
    assert len(call_sites) == 1
    assert call_sites[0][0] == 'docking_node.py'
    assert 'self.mode_handshake.requested' in call_sites[0][1]


def test_mode_diagnostics_are_in_core_recording():
    assert {'/mavros/state', '/task3/requested_mode', '/task3/mode_transition_state',
            '/task3/mode_transition_purpose', '/task3/mode_transition_age_sec',
            '/task3/sequence_state', '/task3/state', '/task3/failsafe_latched',
            '/task3/failsafe_reason', '/task3/actuation_gate',
            '/task3/actuation_gate_reason'}.issubset(CORE_TOPICS)
