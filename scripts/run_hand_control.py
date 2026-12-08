#!/usr/bin/env python3
"""One Mac operator window. UI and network stay independent of MediaPipe worker."""
import argparse
import json
from collections import deque
import multiprocessing as mp
from pathlib import Path
import queue
import socket
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/robotics_tools'))
from robotics_tools.control.protocol import read_key, encode, decode


def _tracking_worker(frames, output, calibration, camera_index, commands=None, mode="autonomous"):
    from robotics_tools.hand_tracking.tracker import LatestFrameCamera, MediaPipeHandTracker
    from robotics_tools.hand_tracking.pointing import PointingEstimator
    from robotics_tools.hand_tracking.calibration import PointingReferenceCapture
    tracker = MediaPipeHandTracker()
    reference = PointingReferenceCapture()
    estimator = None
    reference_error = ''
    reference_active = False
    try:
        if mode != 'manual_stabilized':
            estimator = PointingEstimator(calibration, require_current_reference=True)
    except (ValueError, RuntimeError, OSError, KeyError, TypeError) as error:
        reference_error = str(error)
    camera = LatestFrameCamera(camera_index)
    previous = 0
    manual_filtered = None
    try:
        while True:
            if commands is not None:
                try:
                    command = commands.get_nowait()
                    if command['command'] == 'axis':
                        reference.begin_axis(command['axis'])
                        reference_active = True
                    elif command['command'] == 'save_reference':
                        reference.save(calibration, command['frame_id'], command['reference_error_deg'])
                        estimator = PointingEstimator(calibration, require_current_reference=True)
                        reference_error = ''
                        reference_active = False
                except queue.Empty:
                    pass
                except (ValueError, RuntimeError, OSError, KeyError, TypeError) as error:
                    reference_error = str(error)
            frame, captured = camera.latest()
            if frame is None or captured <= previous:
                time.sleep(.01)
                continue
            previous = captured
            hand = tracker.process(frame, captured)
            reference.observe(hand, frame.shape)
            direction = estimator.update(hand) if estimator is not None and not reference_active else None
            if mode == 'manual_stabilized':
                from robotics_tools.hand_tracking.pointing import index_finger_axis
                observation = index_finger_axis(hand, [1., 1., 1.])
                if observation is None:
                    manual_filtered = None
                    direction = None
                else:
                    axis = observation[0]
                    manual_filtered = axis if manual_filtered is None else .35*axis+.65*manual_filtered
                    direction = manual_filtered
            # Capture time, never completion time: a stalled inference cannot refresh intent.
            sample = (captured, None if direction is None else direction.tolist(), estimator.frame if estimator else '',
                      estimator.observation_std if direction is not None else estimator.angular_std if estimator else None,
                      estimator.expires if estimator else 0,
                      dict(reference=reference.status, reference_error=reference_error,
                           tracking_detected=hand.detected, inference_latency_ms=hand.latency_ms))
            for channel, item in ((output, sample), (frames, tracker.draw(frame, hand, str(sample[1]), calibrated=estimator is not None and time.time() < estimator.expires))):
                try:
                    channel.put_nowait(item)
                except queue.Full:
                    try:
                        channel.get_nowait()
                    except queue.Empty:
                        pass
                    try:
                        channel.put_nowait(item)
                    except queue.Full:
                        pass
    finally:
        tracker.close()
        camera.close()


def tracking_worker(frames, output, calibration, camera_index, commands=None, mode="autonomous"):
    try:
        _tracking_worker(frames, output, calibration, camera_index, commands, mode)
    except Exception as error:
        sample = (time.monotonic(), None, '', None, 0,
                  {'worker_error': str(error), 'guidance': 'Check webcam permissions/index and the installed MediaPipe dependency; restart the webcam worker'})
        try:
            output.put_nowait(sample)
        except queue.Full:
            pass


class Connection:
    def __init__(self, host, port, key, mode="autonomous"):
        self.mode = mode
        self.manual_sample = None
        self.ground_confirmed = False
        self.peer = (socket.gethostbyname(host), port)
        self.key = key
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(.02)
        self.session = None
        self.seq = self.reply_seq = 0
        self.last_reply = 0
        self.round_trip_ms = None
        self.recent_sends = deque(maxlen=32)
        self.status = {}
        self.last_ack = 'No command acknowledgement'
        self.enabled = self.quitting = False
        self.started = mode == 'manual_stabilized' and len(key) >= 32
        self.sample = None
        self.takeoff_key_latched = False
        self.takeoff_prerequisites = None
        self.emergency_pending = threading.Event()
        self.recovery_latched = False
        self.pending = queue.PriorityQueue(16)
        self.disconnect_pending = threading.Event()
        self.stopping = threading.Event()
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def request(self, command):
        if hasattr(self, 'key') and len(self.key) < 32:
            self.last_ack = 'Flight credential unavailable; load the owner-only shared key in Connection'
            return
        if self.recovery_latched and command not in ('EMERGENCY', 'LAND', 'DISARM', 'QUIT'):
            return
        if getattr(self, 'mode', 'autonomous') == 'manual_stabilized' and command in ('TAKEOFF', 'LAND', 'HOLD'):
            self.last_ack = 'Manual mode: pilot throttle for takeoff/landing; Space levels attitude only'
            return
        if command == 'TAKEOFF':
            drone = self.status.get('status', {})
            prerequisites = tuple(drone.get(k) for k in ('armed', 'ready', 'ground', 'mode', 'identity_verified')) + (self.enabled,)
            if self.takeoff_key_latched or prerequisites == self.takeoff_prerequisites:
                return
            self.takeoff_prerequisites = prerequisites
        if command in ('EMERGENCY', 'LAND', 'HOLD', 'QUIT'):
            self.started = True
        if command == 'EMERGENCY':
            self.recovery_latched = True
            self.enabled = False
            self.sample = None
            self.emergency_pending.set()
            while True:
                try: self.pending.get_nowait()
                except queue.Empty: break
            return
        if command == 'ENABLE':
            self.started = True
        if command in ('EMERGENCY', 'LAND', 'HOLD', 'QUIT'):
            self.enabled = False
            self.sample = None
        if command in ('LAND', 'HOLD', 'QUIT'):
            # Supersede queued ordinary requests before recovery, never replay
            # stale arm/takeoff requests after a local recovery interaction.
            while True:
                try:
                    self.pending.get_nowait()
                except queue.Empty:
                    break
        try:
            self.pending.put_nowait((1, time.monotonic_ns(), command))
        except queue.Full:
            self.last_ack = 'Local request queue full; wait for acknowledgement'

    def send(self, command, **extra):
        self.seq += 1
        started = time.monotonic()
        self.sock.sendto(encode(self.key, dict(command=command, time=time.time(),
                          session=self.session, seq=self.seq, mode=self.mode, **extra)), self.peer)
        self.recent_sends.append((self.seq, started))

    def disconnect(self):
        self.disconnect_pending.set()

    def loop(self):
        last_send = 0
        retry = None
        pending_sequence = -1
        emergency_sequence = -1
        last_emergency = 0
        while not self.stopping.is_set():
            try:
                now = time.monotonic()
                if self.disconnect_pending.is_set():
                    if self.session:
                        self.send('RELEASE')
                    self.started = self.enabled = False
                    self.session = self.sample = self.manual_sample = None
                    self.status = {}
                    self.last_reply = 0
                    retry = None
                    while not self.pending.empty():
                        try: self.pending.get_nowait()
                        except queue.Empty: break
                    self.disconnect_pending.clear()
                if self.started and (not self.session or now-self.last_reply > .6):
                    self.round_trip_ms = None
                    if self.mode == 'manual_stabilized' and self.session:
                        if self.enabled or self.status.get('status', {}).get('armed'):
                            self.recovery_latched = True
                        retry = None
                        self.manual_sample = None
                        while not self.pending.empty():
                            try: self.pending.get_nowait()
                            except queue.Empty: break
                    self.session = None
                    self.enabled = False
                    if now-last_send > .2:
                        self.send('HELLO')
                        last_send = now
                if self.session and self.emergency_pending.is_set():
                    if now-last_emergency >= .1:
                        self.send('EMERGENCY')
                        emergency_sequence = self.seq
                        last_emergency = now
                    retry = None
                if self.session and not self.emergency_pending.is_set():
                    try:
                        _, _, command = self.pending.get_nowait()
                        retry = (command, now, now + 2)
                    except queue.Empty:
                        pass
                    if retry and now >= retry[1]:
                        cmd = retry[0]
                        self.send(cmd, **({'ground_confirmed': self.ground_confirmed} if cmd == 'DISARM' and self.mode == 'manual_stabilized' else {}))
                        pending_sequence = self.seq
                        retry = (cmd, now+.15, retry[2]) if now < retry[2] else None
                    if now-last_send > (.04 if self.mode == 'manual_stabilized' else .1):
                        sample = self.sample
                        manual = self.manual_sample
                        if self.mode == 'manual_stabilized':
                            if self.enabled and manual and 0 <= now-manual[0] < .2:
                                self.send('PILOT', pilot=manual[1])
                            else:
                                self.send('HEARTBEAT')
                        elif self.enabled and sample and now-sample[0] < .2:
                            uncertainty = (dict(angular_std_rad=sample[3], reference_valid_until=sample[4])
                                           if len(sample) >= 5 else {})
                            self.send('DIRECTION', direction=sample[1], frame=sample[2], operator_enabled=True, **uncertainty)
                        else:
                            self.send('HEARTBEAT')
                        last_send = now
                try:
                    raw, peer = self.sock.recvfrom(8193)
                    m = decode(self.key, raw)
                    if peer != self.peer or not self.started:
                        continue
                    if self.session and m.get('session') != self.session:
                        continue
                    if self.session and m['seq'] <= self.reply_seq:
                        continue
                    self.session, self.reply_seq = m['session'], m['seq']
                    self.last_reply = time.monotonic()
                    sent = next((sent for seq, sent in self.recent_sends
                                 if seq == m.get('request_seq')), None)
                    if sent is not None:
                        self.round_trip_ms = (self.last_reply-sent)*1000
                        self.recent_sends = deque(((seq, sent) for seq, sent in self.recent_sends
                                                   if seq > m['request_seq']), maxlen=32)
                    self.status = m
                    result = m.get('result', '')
                    if result.startswith('takeoff requested'):
                        self.takeoff_key_latched = True
                        retry = None
                    if m.get('request_seq') == emergency_sequence and m.get('latched'):
                        self.emergency_pending.clear()
                    if result != 'heartbeat' and not result.startswith(('intent accepted', 'REJECTED direction', 'pilot accepted')):
                        self.last_ack = result
                    self.enabled = m.get('enabled', False) and not self.recovery_latched
                    if retry and m.get('request_seq') == pending_sequence:
                        retry = None
                except socket.timeout:
                    pass
            except (OSError, ValueError, KeyError, TypeError):
                self.enabled = False
                time.sleep(.02)

    def close(self):
        self.enabled = False
        self.sample = None
        self.stopping.set()
        self.sock.close()
        self.thread.join(timeout=.2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('autonomous', 'manual_stabilized'), default='autonomous')
    parser.add_argument('--sensitivity', type=float, default=None, help='bounded directional stick fraction (0.02..1)')
    parser.add_argument('--throttle-rate', type=float, default=None, help='throttle fraction per second (0.01..0.5)')
    parser.add_argument('--host', required=True)
    parser.add_argument('--port', type=int, default=7447)
    parser.add_argument('--key-file', default=str(Path.home()/'.config/drone/operator.key'))
    parser.add_argument('--calibration', default=str(ROOT/'calibration_data/hand/pointing_reference.json'))
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--ssh-host', default='', help='SSH user@Pi-host for non-actuating maintenance')
    parser.add_argument('--legacy-window', action='store_true', help='retain the developer OpenCV flight-only window')
    args = parser.parse_args()
    args.manual_preferences = Path.home()/'.config/drone/manual.json'
    try:
        preferences = json.loads(args.manual_preferences.read_text()) if args.manual_preferences.exists() else {}
        args.sensitivity = args.sensitivity if args.sensitivity is not None else preferences.get('sensitivity', .25)
        args.throttle_rate = args.throttle_rate if args.throttle_rate is not None else preferences.get('throttle_rate', .15)
        from robotics_tools.control.manual import ManualPilotInput
        ManualPilotInput(args.sensitivity, args.throttle_rate)
    except (OSError, ValueError, TypeError) as error:
        parser.error('Manual sensitivity preferences: '+str(error))
    if args.legacy_window and args.mode == 'manual_stabilized':
        parser.error('manual piloting uses the integrated application for key release and focus handling')
    if not args.legacy_window:
        from robotics_tools.operator_app import OperatorApplication
        try:
            if Path(args.key_file).stat().st_mode & 0o077:
                raise ValueError('Owner-only operator credential required')
            key = read_key(args.key_file)
        except (OSError, ValueError):
            key = b''  # Maintenance remains accessible; no flight packet can be sent.
        connection = Connection(args.host, args.port, key, args.mode)
        try:
            OperatorApplication(args, connection, mp.get_context('spawn'), tracking_worker).run()
        finally:
            connection.close()
        return
    from robotics_tools.hand_tracking.pointing import PointingEstimator
    PointingEstimator(args.calibration, require_current_reference=True)  # Fail before worker startup.
    import cv2
    import numpy as np
    context = mp.get_context('spawn')
    frames, output = context.Queue(1), context.Queue(1)
    worker = context.Process(target=tracking_worker, args=(frames, output, args.calibration, args.camera), daemon=True)
    worker.start()
    connection = Connection(args.host, args.port, read_key(args.key_file))
    frame = np.zeros((600, 1000, 3), dtype=np.uint8)
    controls = {ord('s'): 'ENABLE', ord('a'): 'ARM', ord('t'): 'TAKEOFF',
                32: 'HOLD', ord('l'): 'LAND', ord('e'): 'EMERGENCY', ord('d'): 'DISARM', ord('q'): 'QUIT'}
    window = 'Drone operator'
    cv2.namedWindow(window)
    try:
        while True:
            try:
                frame = frames.get_nowait()
            except queue.Empty:
                pass
            try:
                sample = output.get_nowait()
                connection.sample = sample if sample[1] is not None else None
                if sample[1] is None and connection.enabled:
                    connection.request('HOLD')
            except queue.Empty:
                pass
            image = cv2.resize(frame, (1000, 600))
            status = connection.status
            connected = time.monotonic()-connection.last_reply < .5
            drone = status.get('status', {})
            lines = [
                'S enable | A arm | T request takeoff | Space hold',
                'L land | E emergency | D disarm on ground | Q safe quit',
                f'Wi-Fi: {"connected" if connected else "disconnected / press S"} | hand authorized: {connection.enabled}',
                f'Ready: {drone.get("ready", False)} | sensors: {drone.get("sensors_available", False)} | localization: {drone.get("localization_valid", False)}',
                f'Controller: {drone.get("connected", False)} | identity: {drone.get("identity_verified", False)} | failsafes: {drone.get("parameters_verified", False)} | pilot: {drone.get("pilot_enabled", False)}',
                f'Armed: {drone.get("armed", "unknown")} | airborne: {drone.get("airborne", "unknown")} | mode: {drone.get("mode", "unknown")}',
                'Navigation/avoidance: '+str(status.get('navigation', 'unavailable')),
                f'Emergency: {drone.get("emergency", False)} | inhibited: {status.get("latched", False)} | landing: {status.get("landing_state", "unknown")}',
                'Controller: '+str(drone.get('detail', 'unavailable')),
                'Blocked: '+str(drone.get('blocked_reasons', 'controller feedback unavailable')),
                'Command: '+connection.last_ack,
                f'Tracking worker: {worker.is_alive()} | quit pending: {connection.quitting}']
            cv2.rectangle(image, (0, 360), (1000, 600), (0, 0, 0), -1)
            for i, line in enumerate(lines):
                cv2.putText(image, line[:150], (8, 375+i*19), cv2.FONT_HERSHEY_SIMPLEX, .4, (255, 240, 180), 1)
            cv2.imshow(window, image)
            key = cv2.waitKey(10) & 0xff
            if key in controls:
                command = controls[key]
                if command == 'QUIT':
                    connection.quitting = True
                    connection.started = True
                connection.request(command)
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                connection.quitting = True
                connection.started = True
                connection.request('QUIT')
                cv2.namedWindow(window)
            if connection.quitting and connected and status.get('safe_to_quit'):
                break
    except KeyboardInterrupt:
        # The ordinary close path remains in the UI until ground/disarmed confirmation.
        connection.request('EMERGENCY')
        raise RuntimeError('Operator process interrupted; onboard/controller failsafes apply. Manual recovery required.')
    finally:
        worker.terminate()
        worker.join(timeout=1)
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
