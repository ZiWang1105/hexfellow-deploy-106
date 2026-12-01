"""A hand without a GP80 (robot.grippers.<side>: null); no device connections."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from hexfellow_deploy.workspace import activate

ROOT = activate(Path(__file__).resolve().parents[1])
from hexfellow_deploy.actuation import deployment
from hexfellow_deploy.control.executor import inactive_absent_grippers
from hexfellow_deploy.control_topics import decode_sensor, encode_sensor
from hexfellow_deploy.gripper_sdk import present_gripper_sides
from hexfellow_deploy.hardware.config import load_deployment
from hexfellow_deploy.hardware.umi_device import sensor_packet
from hexfellow_deploy.interfaces.contract import validate_sensor_packet
from hexfellow_deploy.native import ContinuousGate, StreamEndpoint
from hexfellow_deploy.robot.joints import JOINTS, LEFT, RIGHT
from hexfellow_deploy.robotics.control.mit_command import MitCommand
from hexfellow_deploy.robotics.hardware.x7 import HardwareSafetyError


def measured_packet(right='absent'):
    q = dict.fromkeys(JOINTS, 0.)
    q[JOINTS[0]] = .3
    return dict(timestamp_s=1., joint_positions=q, joint_velocities=dict.fromkeys(JOINTS, 0.),
                gripper_state=dict(left='closed', right=right))


def test_gripper_sides_are_explicit():
    both = dict(left={}, right={})
    assert present_gripper_sides(both) == ('left', 'right')
    assert present_gripper_sides(dict(left={}, right=None)) == ('left',)
    assert present_gripper_sides(dict(left=None, right=None)) == ()
    for bad in (dict(left={}), None, dict(left={}, right={}, middle={})):
        with pytest.raises(ValueError, match='name both hands'):
            present_gripper_sides(bad)


def test_deployment_accepts_a_hand_without_gripper(tmp_path):
    source = ROOT / 'configs/hardware/desktop.yaml'
    data = yaml.safe_load(source.read_text())
    for name in ('controller', 'base_motion', 'cameras'):
        data[name] = str((source.parent / data[name]).resolve())
    for name in ('urdf', 'assembly', 'mapping', 'research_release', 'verification_report'):
        if data['robot'].get(name):
            data['robot'][name] = str((source.parent / data['robot'][name]).resolve())
    data['robot']['grippers']['right'] = None
    path = tmp_path / 'one_gripper.yaml'
    path.write_text(yaml.safe_dump(data))
    loaded = load_deployment(path, mock=True)
    assert loaded['robot']['gripper_sides'] == ['left']
    del data['robot']['grippers']['right']                  # forgetting the hand is not "no gripper"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='name both hands'):
        load_deployment(path, mock=True)


def test_sensor_packet_and_schemas_report_absent():
    targets = SimpleNamespace(measured=lambda position: 'closed')
    state = SimpleNamespace(timestamp=5., q=np.zeros(18), v=np.zeros(18))
    packet = sensor_packet(state, {'left': dict(pos=0., received=4.)}, {'left': targets})
    assert packet['gripper_state'] == dict(left='closed', right='absent') and packet['timestamp_s'] == 4.
    assert sensor_packet(state, {}, {})['timestamp_s'] == 5.                    # no gripper at all
    validate_sensor_packet(packet)
    assert decode_sensor(np.asarray(encode_sensor(packet), float))['gripper_state'] == packet['gripper_state']
    # Existing codes keep their values.
    both = measured_packet(right='open')
    assert encode_sensor(both)[-2:] == [0, 1]


def test_controllers_send_no_gripper_reference_to_a_hand_without_one():
    assert inactive_absent_grippers(dict(left=1, right=0), measured_packet()) == dict(left=1, right=None)
    assert inactive_absent_grippers(dict(left=1, right=0), measured_packet('open')) == dict(left=1, right=0)


class SetterRecorder:
    def __init__(self):
        self.calls = []
        self._last_command_send = None

    def motor_command(self, kind, values):
        self.calls.append((kind, values))

    def set_vehicle_speed(self, *values):
        self.calls.append(('base', values))

    def get_joint_limits(self):
        return [0., 8.]

    def convert_rad_to_positions(self, values, pulses):
        return np.asarray(values) * 1000.

    def get_motor_pulse_per_rotations(self):
        return np.array([6283.])


def endpoint_without_right_gripper(monkeypatch):
    """The production packet path (as in test_native_contract) with only the left GP80."""
    from hexfellow_deploy.control.gripper import BinaryGripperServo
    from hexfellow_deploy.hardware.device import BinaryMotorTargets
    from hexfellow_deploy.hardware.umi_device import native_packet
    from hexfellow_deploy.robotics.hardware.whole_body import WholeBodyState

    monkeypatch.setattr('time.monotonic', lambda: 100.)
    config, mapping, profile, metadata = deployment(ROOT, Path('configs/hardware/desktop.yaml'))
    robot = config['robot']
    robot['grippers']['left'].update(closed_motor_rad=5.5, open_motor_rad=.02, closure_enabled=True)
    robot['grippers']['right'] = None
    measured = measured_packet()
    measured['joint_positions'].update({LEFT[0]: 1.57, RIGHT[0]: -1.57, LEFT[1]: 1.5, RIGHT[1]: 1.5})
    q = np.array(list(measured['joint_positions'].values()))
    health = {s: dict(joint_limits=np.column_stack((profile.sdk_position_lower_rad[i:i+7],
                  profile.sdk_position_upper_rad[i:i+7])).tolist()) for s, i in [('left', 0), ('right', 7)]}
    health.update(theta=dict(range=[0., .422], state='LsBrake'), base={})
    state = WholeBodyState(np.r_[np.zeros(3), q], np.zeros(18),
                           dict.fromkeys(('left', 'right', 'theta', 'base'), 100.), {}, health, {})
    endpoint = object.__new__(StreamEndpoint)
    endpoint.mobile_config, endpoint.mapping = robot, mapping
    endpoint.last_base = np.zeros(3)
    endpoint.fixed_lift_reference = q[0]
    endpoint.fixed_lift_confirmation = {'acceptance': 'observed_stationary_after_brake_receipt'}
    endpoint.fixed_lift_brake_evidence = lambda: dict(brake_received=True)
    endpoint.grippers = {'left': BinaryMotorTargets(robot['grippers']['left'])}
    endpoint.gripper_servos = {'left': BinaryGripperServo(endpoint.grippers['left'].closed,
                                                          endpoint.grippers['left'].opened,
                                                          endpoint.grippers['left'].closed, 1.)}
    endpoint.hands = {'left': SetterRecorder()}

    class PublisherRecorder:
        def __init__(self, hand):
            self.hand = hand

        def check(self):
            pass

        def request(self, opened, *, expires, opening_target):
            self.hand.motor_command('POSITION' if opened == 1 else 'BRAKE',
                                    [opening_target] if opened == 1 else [True])
    endpoint.gripper_publishers = {'left': PublisherRecorder(endpoint.hands['left'])}
    endpoint.devices = {s: SetterRecorder() for s in ('left', 'right', 'theta', 'base')}
    endpoint.command_type = SimpleNamespace(MIT='MIT', POSITION='POSITION', BRAKE='BRAKE')
    endpoint.mit_type = SimpleNamespace
    endpoint.direct_gates = {s: ContinuousGate(s, clock=lambda: 100.) for s in endpoint.devices}
    for gate in endpoint.direct_gates.values():
        gate.transition('active')
    endpoint.write_count, endpoint.retreat_active = 0, False
    reads = []

    def hand_feedback():
        reads.append(1)
        return {'left': dict(pos=endpoint.grippers['left'].closed, vel=0., states=['normal'], received=100.)}
    endpoint.hand_feedback = hand_feedback
    endpoint.check_transport = lambda: None
    endpoint.check_health = lambda *args, **kwargs: None
    mit = MitCommand(LEFT + RIGHT, q[1:], np.linspace(-.02, .02, 14), np.linspace(-.1, .1, 14),
                     profile.mit_servo.kp, profile.mit_servo.kd, 100.)
    bundle = dict(sequence=1, created=100., expires=100.1, received=state.received,
                  source_q=q, positions=q, velocity=np.r_[0., mit.velocity], mit=mit)
    return endpoint, native_packet(bundle, state), state, reads


def test_arms_and_base_run_without_the_right_gripper(monkeypatch):
    endpoint, command, state, reads = endpoint_without_right_gripper(monkeypatch)
    assert endpoint.gripper_sides == ('left',)
    endpoint.extras = dict(sequence=1, base=[.02, 0., .01], grippers=dict(left=1, right=None))
    endpoint.publish_frame(command, state)
    assert [kind for kind, _ in endpoint.devices['right'].calls] == ['MIT']      # the right arm still moves
    assert endpoint.devices['base'].calls[-1][0] == 'base'
    assert endpoint.hands['left'].calls[-1][0] == 'POSITION' and reads


@pytest.mark.parametrize('request_value', [0, 1])
def test_gripper_commands_to_a_hand_without_one_are_refused(monkeypatch, request_value):
    endpoint, command, state, _ = endpoint_without_right_gripper(monkeypatch)
    endpoint.extras = dict(sequence=1, base=[0., 0., 0.], grippers=dict(left=None, right=request_value))
    with pytest.raises(HardwareSafetyError, match='right: this hand has no gripper'):
        endpoint.publish_frame(command, state)
    assert all(not device.calls for device in endpoint.devices.values())
