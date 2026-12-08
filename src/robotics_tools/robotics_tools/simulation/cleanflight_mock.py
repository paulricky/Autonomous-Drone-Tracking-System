"""Deterministic fictitious ANGLE-mode plant and MSP PTY; never opens real hardware.

This is a software fixture, not a firmware emulator or vehicle commissioning data.
"""
import argparse
import json
import math
import os
from pathlib import Path
import pty
import struct
import time

import numpy as np


def simulated_profile():
    """Explicitly simulated calibration; the native adapter rejects it for hardware output."""
    control = dict(max_tilt=.4, max_yaw_rate=.6, yaw_gain=1., yaw_damping=.2,
                   roll_us_per_rad=400., pitch_us_per_rad=400., yaw_us_per_rad_s=400.,
                   roll_sign=1., pitch_sign=1., yaw_sign=1., state_max_age=.2,
                   feedback_max_age=.2, command_max_age=.15, max_position_variance=.2,
                   takeoff_height=.4, vertical_speed=.2, landing_speed=.15,
                   ground_height=.25, ground_tolerance=.025, ground_speed=.08,
                   ground_dwell=.5, operation_timeout=20., max_acceleration=1., max_jerk=10.,
                   battery_min=10., battery_max=13., channel_map=list(range(8)),
                   max_attitude_variance=.1, ground_angular_speed=.08,
                   neutral=[1500, 1500, 1500, 1000, 1000, 2000, 1000, 1000],
                   arm_aux=4, angle_aux=5, arm_on=2000, arm_off=1000, angle_on=2000,
                   idle_throttle=1000, throttle_us=[1000., 1400., 1800.],
                   specific_thrust=[0., 9.80665, 19.6133],
                   hold_gains=dict(kp=2., kd=2., ki=.1, integral_limit=.2, max_error=1.))
    snapshots = {1: bytes([0, 1, 19]), 2: b'CLFL', 3: bytes([1, 13, 0]),
                 4: b'SRF3\x01\x00', 34: bytes([0, 0, 32, 48, 1, 1, 32, 48]),
                 36: struct.pack('<I', (1 << 14) | (1 << 8) | (1 << 1)),
                 44: bytes([0]) + struct.pack('<HHH', 1900, 1500, 1100) + bytes([0]) + struct.pack('<HH', 885, 2115),
                 59: bytes([1]), 64: bytes(range(8)), 75: struct.pack('<BBHBHB', 1, 100, 1360, 0, 100, 0),
                 77: bytes([0, 0, 0]) * 8, 111: bytes([90, 0, 70, 70, 70, 0, 50, 0, 0, 0, 0]),
                 114: struct.pack('<5H', 1500, 1000, 2000, 1000, 1360)+bytes(12),
                 119: bytes([0, 1, 27]), 125: bytes(5),
                 160: struct.pack('<III', 1, 2, 3)}
    evidence = {name: 'deterministic simulated fixture; NOT PHYSICAL EVIDENCE' for name in (
        'technician', 'firmware_source', 'rc_input_and_channel_map_test', 'angle_mode_test',
        'aux_arm_test', 'ground_detector_test', 'serial_loss_failsafe_test',
        'process_loss_failsafe_test', 'independent_recovery_test', 'thrust_and_voltage_test',
        'imu_axis_scale_bias_test', 'timing_test', 'takeoff_landing_clearance_test')}
    return dict(schema=1, firmware_family='Cleanflight', controller_board='SPRACINGF3_ACRO',
                simulated=True, evidence=evidence, control=control,
                expected_packets={str(k): v.hex() for k, v in snapshots.items()},
                imu=dict(acceleration_scale=[.01]*3, gyro_scale=[.001]*3,
                         acceleration_bias=[0.]*3, gyro_bias=[0.]*3,
                         body_from_controller=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                         acceleration_variance=.0001, angular_variance=.0001,
                         attitude_variance=.0001, timestamp_uncertainty_s=.005,
                         sample_latency_s=0.),
                navigation=dict(verified_launch_minimum=[-1., -1., -.35],
                                verified_launch_maximum=[2., 1., 1.2], verified_launch_lifetime_s=30.,
                                max_velocity=.3, max_acceleration=1., max_yaw_rate=.6,
                                vehicle_clearance_m=.1, braking_acceleration_mps2=1.,
                                actuation_latency_s=.05, localization_margin_m=.05, max_jerk=10.))


def write_simulated_setup(directory, port=7447):
    """Generate a complete inert application configuration, never a physical profile."""
    import secrets
    import yaml
    root = Path(directory).resolve()
    root.mkdir(parents=True, exist_ok=True)
    profile = simulated_profile()
    profile_path, key_path, config_path = root/'simulated-profile.json', root/'operator.key', root/'simulation.yaml'
    if any(p.exists() for p in (profile_path, key_path, config_path)):
        raise FileExistsError('simulation setup must use a new directory; existing evidence is preserved')
    profile_path.write_text(json.dumps(profile, indent=2))
    key_path.write_text(secrets.token_hex(32))
    key_path.chmod(0o600)
    # Exercise a camera cadence with processing headroom below the unchanged
    # 200 ms visual watchdog. At 10 Hz, one 100 ms cold/slow frame consumes the
    # entire budget before its correction arrives, correctly triggering recovery.
    perception = dict(mode='synthetic', fusion_enabled=True, frame_rate=20., mounting_verified=True,
                      synthetic_baseline_m=.055, expected_baseline_m=.055, baseline_tolerance_m=.000001,
                      body_from_left_optical_translation=[0., 0., 0.],
                      body_from_left_optical_rotation_vector=[0., 0., 0.],
                      synthetic_world_origin_offset=[0., 0., .25], initial_body_position=[0., 0., 0.],
                      visual_position_variance=.0004, visual_attitude_variance=.01,
                      bias_walk_variance=.00001, gyro_bias_walk_variance=.00001, max_position_variance=.2,
                      fusion_max_visual_age=.2, fusion_max_imu_gap=.1,
                      stationary_acceleration_error=.1, stationary_rate=.03,
                      sensor_timestamp_uncertainty_s=.005, range_variance=.0001,
                      range_ground_distance=.25, results_directory=str(root/'perception'), static_obstacle=True)
    navigation = dict(profile['navigation'], system_mode='physical', simulate_vehicle=False,
                      auto_start=False, forward_only=True, unknown_is_free=False,
                      use_perception_map=True, hardware_output_enabled=False, map_resolution_m=.1,
                      map_minimum=[-1.5, -1.5, -.5], map_maximum=[4., 1.5, 2.],
                      state_topic='perception/state_estimate', heading_tolerance=.1, stop_speed=.03,
                      takeoff_height=.4, lookahead_m=.5, max_pair_delta_s=.005,
                      map_observation_lifetime_s=.5, tracking_kp=2., tracking_kd=2.,
                      tracking_ki=.1, tracking_integral_limit=.2, planning_timeout=.2,
                      velocity_resolution=.1, goal_position_tolerance=.1, goal_velocity_tolerance=.03)
    nodes = dict(stereo_perception=perception, autonomy_pipeline=navigation,
                 onboard_health=dict(simulation_mode=True),
                 cleanflight_adapter=dict(commissioning_file=str(profile_path),
                     serial_device=str(root/'controller'), baud_rate=115200,
                     hardware_output_enabled=False, simulation_mode=True),
                 operator_receiver=dict(key_file=str(key_path), bind_address='127.0.0.1', port=port,
                     reference_frame_id='simulated_map', require_pointing_uncertainty=True,
                     maximum_pointing_angular_std_rad=.1))
    config = {name: {'ros__parameters': values} for name, values in nodes.items()}
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    return config_path, profile_path, key_path


def rotation(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])


class MockPlant:
    def __init__(self, profile):
        self.profile = profile
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.rpy = np.zeros(3)
        self.rates = np.zeros(3)
        self.channels = np.array(profile['control']['neutral'], dtype=float)
        self.armed = False
        self.last_rc = -1e9
        self.specific_force = np.array([0., 0., 9.80665])
        self.rc_frames = 0
        self.unsafe_disarms = 0

    def command(self, payload, now):
        if len(payload) != 16:
            return False
        values = np.array(struct.unpack('<8H', payload))
        if (values < 900).any() or (values > 2100).any():
            return False
        self.channels = values
        c = self.profile['control']
        requested = bool(values[c['arm_aux']] == c['arm_on'])
        if self.armed and not requested and self.position[2] > .025:
            self.unsafe_disarms += 1
        self.armed = requested
        self.last_rc = now
        self.rc_frames += 1
        return True

    def step(self, dt, now):
        c = self.profile['control']
        if self.armed and now-self.last_rc > .3:
            # Fictitious independent FC failsafe. Never certification of Cleanflight's real response.
            desired = np.zeros(3)
            thrust = 8.8
        elif self.armed:
            desired = np.array([(self.channels[0]-1500)/c['roll_us_per_rad'],
                                (self.channels[1]-1500)/c['pitch_us_per_rad'],
                                (self.channels[2]-1500)/c['yaw_us_per_rad_s']])
            thrust = float(np.interp(self.channels[3], c['throttle_us'], c['specific_thrust']))
        else:
            desired = np.zeros(3)
            thrust = 0.
        previous = self.rpy.copy()
        self.rpy[:2] += (desired[:2]-self.rpy[:2])*min(1., dt/.12)
        self.rpy[2] += desired[2]*dt
        self.rates = (self.rpy-previous)/dt
        attitude = rotation(self.rpy)
        acceleration = attitude @ np.array([0., 0., thrust]) - [0., 0., 9.80665] - .2*self.velocity
        self.position += self.velocity*dt + .5*acceleration*dt*dt
        self.velocity += acceleration*dt
        if self.position[2] <= 0:
            self.position[2] = 0.
            self.velocity[2] = max(0., self.velocity[2])
            if not self.armed:
                self.velocity[:2] *= .5
            acceleration[2] = 0.
        self.specific_force = attitude.T @ (acceleration + [0., 0., 9.80665])

    def response(self, command, now):
        if command == 101:
            flags = int(self.armed) | (2 if self.channels[5] == 2000 else 0)
            if self.armed and now-self.last_rc > .3:
                flags |= 4
            return struct.pack('<HHHIB', 1000, 0, 1, flags, 0)
        if command == 102:
            a = np.rint(self.specific_force/.01).astype(int)
            g = np.rint(self.rates/.001).astype(int)
            return struct.pack('<9h', *np.clip(a, -32768, 32767), *np.clip(g, -32768, 32767), 0, 0, 0)
        if command == 108:
            angles = np.rad2deg(self.rpy)*[10., -10., -1.]
            return struct.pack('<3h', *np.clip(np.rint(angles).astype(int), -32768, 32767))
        if command == 105:
            return struct.pack('<8H', *self.channels.astype(int))
        if command == 110:
            return struct.pack('<BHHH', 115, 0, 0, 0)
        text = self.profile['expected_packets'].get(str(command))
        return bytes.fromhex(text) if text is not None else None


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Range
    from std_msgs.msg import String
    from flight_interfaces.msg import VehicleState
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device-link', required=True)
    parser.add_argument('--profile', required=True)
    args = parser.parse_args()
    profile = json.loads(Path(args.profile).read_text())
    if profile.get('simulated') is not True:
        parser.error('mock plant accepts simulated profiles only')
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    link = Path(args.device_link)
    if link.exists() or link.is_symlink():
        parser.error('use a new temporary device link; existing files are preserved')
    link.symlink_to(os.ttyname(slave))
    rclpy.init()
    node = rclpy.create_node('cleanflight_simulated_hardware')
    # These are replaceable sensor samples. Reliable DDS backpressure from a
    # busy renderer must not stall the independent simulated serial controller.
    truth_pub = node.create_publisher(VehicleState, 'state/ground_truth', qos_profile_sensor_data)
    pose_pub = node.create_publisher(Odometry, 'simulation/body_pose', qos_profile_sensor_data)
    range_pub = node.create_publisher(Range, 'flight/range', qos_profile_sensor_data)
    status_pub = node.create_publisher(String, 'simulation/controller_status', 1)
    plant = MockPlant(profile)
    faults = set()
    def inject(message):
        request = json.loads(message.data)
        name = request['fault']
        if name not in ('serial_loss', 'low_battery', 'identity_mismatch'):
            raise ValueError('unsupported simulated hardware fault')
        with plant_lock:
            if request.get('enabled', True):
                faults.add(name)
            else:
                faults.discard(name)
    fault_sub = node.create_subscription(String, 'simulation/fault', inject, 1)
    # The controller must keep servicing MSP while ROS visualization is busy,
    # just as the real FC is independent of the companion ROS executor.
    import threading
    plant_lock = threading.Lock()
    stopped = threading.Event()
    service_errors = []
    pending = bytearray()
    previous = time.monotonic()
    maximum_service_gap = 0.

    def service_tick():
        nonlocal previous, maximum_service_gap
        now = time.monotonic()
        maximum_service_gap = max(maximum_service_gap, now-previous)
        dt = min(.02, now-previous)
        previous = now
        plant.step(max(.001, dt), now)
        try:
            pending.extend(os.read(master, 2048))
        except BlockingIOError:
            pass
        except OSError:
            pending.clear()
        # Parse a bounded number of requests per tick; all writes remain in a PTY.
        for _ in range(32):
            if len(pending) < 6:
                break
            if pending[:3] != b'$M<':
                del pending[0]
                continue
            length, command = pending[3], pending[4]
            if len(pending) < length+6:
                break
            data = bytes(pending[5:5+length])
            checksum = length ^ command
            for value in data:
                checksum ^= value
            valid = pending[5+length] == checksum
            del pending[:length+6]
            if not valid:
                continue
            if 'serial_loss' in faults:
                continue
            payload = (b'' if plant.command(data, now) else None) if command == 200 else plant.response(command, now)
            if command == 110 and 'low_battery' in faults:
                payload = struct.pack('<BHHH', 90, 0, 0, 0)
            if command == 160 and 'identity_mismatch' in faults:
                payload = bytes(12)
            rejected = payload is None
            payload = payload or b''
            checksum = len(payload) ^ command
            for value in payload:
                checksum ^= value
            os.write(master, b'$M'+(b'!' if rejected else b'>')+bytes([len(payload), command])+payload+bytes([checksum]))
    def publish_snapshot():
        if service_errors:
            raise RuntimeError('simulated controller service failed') from service_errors[0]
        with plant_lock:
            position, velocity = plant.position.copy(), plant.velocity.copy()
            rpy = plant.rpy.copy()
            armed, frames, unsafe = plant.armed, plant.rc_frames, plant.unsafe_disarms
            service_gap = maximum_service_gap
        stamp = node.get_clock().now().to_msg()
        state = VehicleState()
        state.header.stamp, state.header.frame_id = stamp, 'map'
        state.position.x, state.position.y, state.position.z = map(float, position)
        state.velocity.x, state.velocity.y, state.velocity.z = map(float, velocity)
        state.valid, state.ground_truth = True, True
        truth_pub.publish(state)
        pose = Odometry()
        pose.header = state.header
        pose.pose.pose.position = state.position
        r, p, y = rpy/2
        pose.pose.pose.orientation.x = math.sin(r)*math.cos(p)*math.cos(y)-math.cos(r)*math.sin(p)*math.sin(y)
        pose.pose.pose.orientation.y = math.cos(r)*math.sin(p)*math.cos(y)+math.sin(r)*math.cos(p)*math.sin(y)
        pose.pose.pose.orientation.z = math.cos(r)*math.cos(p)*math.sin(y)-math.sin(r)*math.sin(p)*math.cos(y)
        pose.pose.pose.orientation.w = math.cos(r)*math.cos(p)*math.cos(y)+math.sin(r)*math.sin(p)*math.sin(y)
        pose_pub.publish(pose)
        ray = Range()
        ray.header.stamp, ray.header.frame_id = stamp, 'range_down'
        ray.min_range, ray.max_range = .1, .8
        ray.range = float(position[2]+profile['control']['ground_height'])
        range_pub.publish(ray)
        status_pub.publish(String(data=json.dumps(dict(armed=armed, rc_frames=frames,
                                                       unsafe_disarms=unsafe, position=position.tolist(),
                                                       maximum_service_gap_s=service_gap))))
    def service():
        try:
            while not stopped.is_set():
                with plant_lock:
                    service_tick()
                stopped.wait(.001)
        except Exception as error:
            service_errors.append(error)
            stopped.set()
    worker = threading.Thread(target=service, name='simulated-msp-controller', daemon=True)
    worker.start()
    node.create_timer(.02, publish_snapshot)
    try:
        rclpy.spin(node)
    finally:
        stopped.set()
        worker.join(timeout=1.)
        node.destroy_node()
        rclpy.shutdown()
        link.unlink(missing_ok=True)
        os.close(master)
        os.close(slave)


if __name__ == '__main__':
    main()
