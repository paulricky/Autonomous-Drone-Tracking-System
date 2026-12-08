#!/usr/bin/env python3
"""Exercise the real onboard application against synthetic stereo and an MSP PTY.

No physical devices are mapped. Truth is used only by the camera renderer and
this evaluator. Commands enter through the authenticated operator UDP interface.
"""
import argparse
import hashlib
import hmac
import json
import os
from pathlib import Path
import signal
import resource
import socket
import subprocess
import time


def run(root, scenario):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from flight_interfaces.msg import VehicleState, TimedTrajectory, GroundObservation
    from diagnostic_msgs.msg import DiagnosticArray
    from robotics_tools.simulation.cleanflight_mock import write_simulated_setup

    output = root / scenario
    config, _, key_path = write_simulated_setup(output)
    if scenario == 'stereo_lifecycle':
        import yaml
        data = yaml.safe_load(config.read_text())
        data['cleanflight_adapter']['ros__parameters']['ground_source'] = 'stereo'
        data['stereo_perception']['ros__parameters'].update(mounting_verified=True,
            range_variance=0., range_ground_distance=0.)
        config.write_text(yaml.safe_dump(data))
    key = key_path.read_text().strip().encode()
    node = rclpy.create_node('cleanflight_integration_observer')
    status, plant, estimates, trajectories, replies = [], [], [], [], []
    transitions = []
    latest_clearance, latest_ground = {}, {}
    def clearance(message):
        latest_clearance.clear()
        latest_clearance.update(json.loads(message.data))
    def ground(message):
        latest_ground.update(valid=message.valid, attitude_valid=message.attitude_valid,
            distance=message.vertical_distance_m, variance=message.variance_m2,
            normal=[message.normal.x, message.normal.y, message.normal.z], detail=message.detail)
    def controller_status(message):
        value = json.loads(message.data)
        status.append(value)
        # Keep the onset of a failed transition, not only its final latched state.
        if len(transitions) < 1000:
            transitions.append(dict(time=time.monotonic(), status=value,
                                    plant=plant[-1] if plant else None,
                                    clearance=dict(latest_clearance), ground=dict(latest_ground)))
    diagnostics = []
    def diagnostic(message):
        for value in message.status:
            if value.name == 'stereo_perception':
                diagnostics.append(dict(message=value.message, values={item.key:item.value for item in value.values}))
        del diagnostics[:-32]
    subscriptions = [
        node.create_subscription(String, 'flight/status', controller_status, 10),
        node.create_subscription(String, 'simulation/controller_status', lambda m: plant.append(json.loads(m.data)), 10),
        node.create_subscription(VehicleState, 'perception/state_estimate', lambda m: estimates.append(
            dict(valid=m.valid, ground_truth=m.ground_truth, z=m.position.z)), qos_profile_sensor_data),
        node.create_subscription(TimedTrajectory, 'planning/trajectory', lambda m: trajectories.append(m), 10),
        node.create_subscription(DiagnosticArray, 'perception/diagnostics', diagnostic, 10),
        node.create_subscription(String, 'flight/clearance', clearance, 1),
        node.create_subscription(GroundObservation, 'perception/ground', ground, qos_profile_sensor_data),
    ]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    sequence, session, last_heartbeat = 0, None, 0.
    checkpoints = []
    faults = node.create_publisher(String, 'simulation/fault', 1)

    def send(command, **values):
        nonlocal sequence
        sequence += 1
        payload = json.dumps(dict(time=time.time(), command=command, seq=sequence,
                                  session=session, **values), separators=(',', ':')).encode()
        sock.sendto(hmac.new(key, payload, hashlib.sha256).hexdigest().encode()+b'\n'+payload,
                    ('127.0.0.1', 7447))

    def spin(duration=.05, heartbeat=True):
        nonlocal session, last_heartbeat
        deadline = time.monotonic()+duration
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError('onboard launch exited; inspect launch.log')
            rclpy.spin_once(node, timeout_sec=.01)
            now = time.monotonic()
            if heartbeat and now-last_heartbeat > .1:
                send('HEARTBEAT' if session else 'HELLO')
                last_heartbeat = now
            try:
                packet = sock.recv(8192)
                signature, payload = packet.split(b'\n', 1)
                if not hmac.compare_digest(signature, hmac.new(key, payload, hashlib.sha256).hexdigest().encode()):
                    raise RuntimeError('unauthenticated operator reply')
                reply = json.loads(payload)
                replies.append(reply)
                session = reply['session']
            except BlockingIOError:
                pass

    def wait(name, predicate, limit=15, heartbeat=True):
        deadline = time.monotonic()+limit
        while time.monotonic() < deadline:
            spin(heartbeat=heartbeat)
            if predicate():
                checkpoints.append(name)
                return
        latest = status[-1] if status else None
        raise AssertionError(f'{name} timed out; status={latest}; reply={replies[-1] if replies else None}')

    result = dict(scenario=scenario, simulated=True, physical_validation=False, passed=False)
    begun = time.monotonic()
    usage_before = resource.getrusage(resource.RUSAGE_CHILDREN)
    with (output/'launch.log').open('w') as log:
        process = subprocess.Popen(['ros2', 'launch', 'robotics_bringup', 'cleanflight_sim.launch.py',
                                    f'config:={config}'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            wait('authenticated session', lambda: session is not None)
            wait('live simulated sensor and controller observations', lambda: status and plant and estimates)
            spin(3)
            assert plant and not any(p['armed'] or p['rc_frames'] for p in plant), 'startup sent RC/armed'
            if scenario == 'telemetry':
                # Dashboard telemetry needs no ENABLE/ARM/TAKEOFF or flight readiness.
                wait('fresh controller battery measurement', lambda:
                     status[-1].get('battery_voltage_valid') is True and
                     10. <= status[-1].get('battery_voltage_v', 0) <= 13.)
                faults.publish(String(data=json.dumps(dict(fault='serial_loss', enabled=True))))
                wait('stale battery measurement withdrawn', lambda:
                     status[-1].get('battery_voltage_valid') is False and
                     status[-1].get('battery_voltage_v') is None, 3)
                assert not any(p['armed'] or p['rc_frames'] for p in plant), 'telemetry emitted actuator output'
                checkpoints.append('read-only telemetry never enables actuator output')
                result['passed'] = True
                return result
            send('ENABLE')
            wait('commissioned simulated readiness', lambda: status and status[-1]['ready'])
            assert any(e['valid'] and not e['ground_truth'] for e in estimates), 'no independent fused estimate'
            send('ARM')
            wait('ARM telemetry confirmation', lambda: status[-1]['armed'])
            send('TAKEOFF')
            wait('measured takeoff and hold', lambda: status[-1]['phase']=='hold' and plant[-1]['position'][2]>.3)
            # An airborne D is rejected by both the operator gateway and actuator policy.
            send('DISARM')
            spin(.3)
            assert status[-1]['armed'] and not plant[-1]['unsafe_disarms']
            if scenario in ('serial_loss', 'low_battery'):
                frames = plant[-1]['rc_frames']
                faults.publish(String(data=json.dumps(dict(fault=scenario, enabled=True))))
                wait('critical hardware fault inhibits output', lambda: status[-1]['navigation_fault'], 3)
                spin(.4)
                assert plant[-1]['rc_frames'] <= frames+5, 'output continued after critical fault'
                faults.publish(String(data=json.dumps(dict(fault=scenario, enabled=False))))
                spin(3)
                send('ENABLE')
                spin(.3)
                assert status[-1]['navigation_fault'] and not status[-1].get('navigation_active', False)
                checkpoints.append('restored telemetry never resumes autonomous output')
                result['passed'] = True
                return result
            elif scenario == 'operator_loss':
                wait('operator-loss recovery latch', lambda: status[-1]['emergency'], 3, heartbeat=False)
                send('HELLO')
                spin(.8)
                send('ENABLE')
                spin(.5)
                assert status[-1]['emergency'] and not status[-1]['navigation_active'], 'reconnect cleared recovery'
            else:
                initial = plant[-1]['position'][0]
                deadline = time.monotonic()+10
                while time.monotonic() < deadline and plant[-1]['position'][0]-initial < .15:
                    send('DIRECTION', direction=[1., 0., 0.], frame='simulated_map', operator_enabled=True,
                         angular_std_rad=.01, reference_valid_until=time.time()+60)
                    spin(.1)
                assert trajectories and plant[-1]['position'][0]-initial >= .15, 'pointing did not produce planned movement'
                checkpoints.append('pointing through fused planning and physical RC controller')
                send('HOLD')
                spin(.3)
                send('LAND')
            wait('measured ground dwell', lambda: status[-1]['ground'] and status[-1]['armed'], 20)
            send('DISARM')
            wait('DISARM telemetry confirmation', lambda: not status[-1]['armed'] and status[-1]['ground'])
            send('QUIT')
            wait('safe shutdown confirmation', lambda: replies and replies[-1]['safe_to_quit'])
            assert not any(p['unsafe_disarms'] for p in plant), 'airborne AUX disarm'
            result['passed'] = True
        except Exception as exc:
            result['error'] = str(exc)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            result.update(checkpoints=checkpoints, statuses=status[-20:], plant=plant[-20:],
                          transitions=transitions,
                          estimates=len(estimates), trajectories=len(trajectories), replies=replies[-10:],
                          perception_diagnostics=diagnostics)
            usage = resource.getrusage(resource.RUSAGE_CHILDREN)
            result['profiling'] = dict(wall_s=time.monotonic()-begun,
                child_user_cpu_s=usage.ru_utime-usage_before.ru_utime,
                child_system_cpu_s=usage.ru_stime-usage_before.ru_stime,
                child_max_rss_kib=usage.ru_maxrss, platform='Linux software fixture; not Raspberry Pi measurements')
            (output/'result.json').write_text(json.dumps(result, indent=2))
            sock.close()
            node.destroy_node()
    return result


def main():
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--scenarios', nargs='+', choices=['lifecycle', 'stereo_lifecycle', 'operator_loss', 'serial_loss', 'low_battery', 'telemetry'],
                        default=['lifecycle', 'operator_loss', 'serial_loss', 'low_battery'])
    args = parser.parse_args()
    rclpy.init()
    try:
        results = [run(args.output.resolve(), s) for s in args.scenarios]
        for result in results:
            print(json.dumps({k: result[k] for k in ('scenario', 'passed', 'checkpoints')}, indent=2))
            if not result['passed']:
                print(result['error'])
        return 0 if all(r['passed'] for r in results) else 1
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
