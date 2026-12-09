"""Unified Intel Mac operator window using existing UDP control and SSH maintenance."""
from __future__ import annotations

import base64
import json
import math
from pathlib import Path
import queue
import shlex
import subprocess
import threading
import time

import cv2
import numpy as np

from robotics_tools.perception.calibration_session import CaptureSettings, validate_acquisition_settings
from robotics_tools.operations import EVIDENCE_FIELDS, EVIDENCE_KINDS, MODES
from robotics_tools.operator_service import IMAGE_VIEWS


class RemoteMaintenance:
    """One SSH process and bounded latest snapshot; never forwards flight commands."""
    def __init__(self):
        self.process = None
        self.snapshot = {}
        self.received = 0
        self.events = queue.Queue(32)
        self.pending = queue.Queue(16)
        self.error = 'Connect maintenance to a running onboard container first'
        self.sequence = 0
        self.generation = 0
        self.state = 'disconnected'
        self.hello_id = None
        self.threads = []
        self.clock_offset = 0

    def connect(self, host, container, config='/var/lib/robotics/config/hardware.yaml'):
        self.close()
        if not host or host.startswith('-') or any(c.isspace() for c in host):
            raise ValueError('Enter SSH user@Pi-host; configure SSH keys and verify the host key first')
        if not container or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-' for c in container):
            raise ValueError('Enter an existing onboard container name')
        if config not in ('/var/lib/robotics/config/hardware.yaml', '/var/lib/robotics/config/physical_flight.yaml'):
            raise ValueError('Select hardware.yaml for bench diagnostics or physical_flight.yaml for production')
        command = shlex.join(['docker', 'exec', '-i', container, 'bash', '-lc',
            'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec python3 -u -m robotics_tools.operator_service --config '+shlex.quote(config)])
        process = subprocess.Popen(['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5',
            host, command], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
        self.process = process
        self.error = ''
        self.state = 'connecting'
        generation = self.generation
        pending, events = self.pending, self.events
        self.sequence += 1
        self.hello_id = self.sequence
        pending.put_nowait(dict(id=self.hello_id, command='hello'))
        deadline = time.monotonic() + 15
        def failed(detail):
            if generation == self.generation:
                self.state = 'failed'
                self.error = detail
        def receive():
            try:
                for line in process.stdout:
                    if generation != self.generation:
                        return
                    if len(line) > 16 * 1024 * 1024:
                        raise ValueError('Remote diagnostic packet exceeded limit')
                    packet = json.loads(line)
                    if 'snapshot' in packet:
                        self.snapshot = packet['snapshot']
                        self.received = time.monotonic()
                    for reply in packet.get('replies', []):
                        if reply.get('id') == self.hello_id:
                            if 'error' in reply:
                                failed(reply['error'])
                            else:
                                self.state = 'connected'
                                self.error = ''
                                generated = packet.get('snapshot', {}).get('remote_unix')
                                if type(generated) in (int, float) and math.isfinite(generated):
                                    self.clock_offset = time.time() - generated
                        events.put(reply, timeout=1)
                    if packet.get('error'):
                        self.error = packet['error']
                        events.put({'error': packet['error']}, timeout=1)
                    self.snapshot['_clock_offset_s'] = self.clock_offset
                if generation == self.generation:
                    failed(self.error or 'Maintenance disconnected; reconnect to the running container. Native watchdogs remain independent.')
            except Exception as error:
                if generation == self.generation:
                    failed(str(error) or 'Maintenance response queue full; reconnect after checking GUI responsiveness')
        def send():
            try:
                while process.poll() is None and generation == self.generation:
                    if self.state == 'failed':
                        process.stdin.close()
                        return
                    if self.state == 'connecting' and time.monotonic() > deadline:
                        failed('Maintenance initialization timed out; inspect SSH, container and exclusive-session ownership')
                        process.stdin.close()
                        return
                    try:
                        request = pending.get(timeout=.2)
                    except queue.Empty:
                        continue
                    process.stdin.write(json.dumps(request, allow_nan=False) + '\n')
                    process.stdin.flush()
            except (BrokenPipeError, OSError) as error:
                if generation == self.generation:
                    failed(str(error))
        def errors():
            for line in process.stderr:
                if generation == self.generation:
                    self.error = line.strip()[-1000:]
        for action in (receive, send, errors):
            thread = threading.Thread(target=action, daemon=True)
            self.threads.append(thread)
            thread.start()
        return self.hello_id

    def request(self, command, **values):
        if self.process is None or self.process.poll() is not None:
            raise ValueError(self.error or 'Connect maintenance to a running onboard container first')
        if self.state != 'connected':
            raise ValueError(self.error or 'Maintenance initialization is pending; wait for the authenticated hello response')
        if command == 'hello':
            raise ValueError('Maintenance is already initialized; reconnect to refresh installation identity')
        self.sequence += 1
        self.pending.put_nowait(dict(id=self.sequence, command=command, **values))
        return self.sequence

    def close(self):
        self.generation += 1
        if self.process and self.process.poll() is None:
            try:
                if self.process.stdin:
                    self.process.stdin.close()
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=1)
        self.process = None
        for thread in self.threads:
            thread.join(timeout=.25)
        self.threads = []
        self.pending = queue.Queue(16)
        self.events = queue.Queue(32)
        self.snapshot = {}
        self.received = 0
        self.state = 'disconnected'
        self.error = 'Connect maintenance to a running onboard container first'
        self.hello_id = None
        self.clock_offset = 0


class OperatorApplication:
    def __init__(self, args, connection, context, worker_target):
        import tkinter as tk
        from tkinter import ttk
        self.tk, self.ttk = tk, ttk
        self.root = tk.Tk()
        self.closed = False
        self.full_width_labels = []
        self.root.title('Drone operator — output requires native commissioning and authorization')
        self.root.geometry(f'{min(1240, self.root.winfo_screenwidth()-40)}x{min(850, self.root.winfo_screenheight()-80)}')
        self.root.minsize(960, 620)
        self.args, self.connection = args, connection
        from robotics_tools.control.manual import ManualPilotInput
        self.manual_input = ManualPilotInput(getattr(args, 'sensitivity', .25), getattr(args, 'throttle_rate', .15))
        self.release_jobs = {}
        self.mode = tk.StringVar(value=getattr(args, 'mode', 'autonomous'))
        self.context, self.worker_target = context, worker_target
        self.worker = None
        self.frames, self.output, self.worker_commands = context.Queue(1), context.Queue(1), context.Queue(8)
        self.maintenance = RemoteMaintenance()
        self.callbacks = {}
        self.photos = {}
        self.displayed_images = {}
        self.displayed_text = {}
        self.last_frame = 0
        self.latest_sample = None
        self.webcam_frame = None
        self.last_webcam_render = 0
        self.worker_status = {}
        self.pair_ids = []
        self.last_dataset_signature = None
        self.inspecting_pair = False
        self.depth_result = None
        self.last_diagnostic_received = None
        self.last_dashboard_received = None
        self.active_monitor_selection = None
        self.dashboard_view = tk.StringVar(value='raw')
        self.diagnostic_view = 'none'
        self.operation_started = None
        self.event_rows = []
        self.last_event_state = {}
        self.emergency_observed = False
        self.last_fault_report = ''
        self.last_dashboard_update = 0
        self.critical = tk.StringVar(value='Disconnected. Arming state, actuator inhibition and localization are UNAVAILABLE.')
        self.notice = tk.StringVar(value='Startup never arms. Use Connection to initialize maintenance; flight authorization uses S separately.')
        self.critical_label = ttk.Label(self.root, textvariable=self.critical, foreground='#ae1900', wraplength=1210, font=('', 12, 'bold'))
        self.critical_label.pack(fill='x', padx=8, pady=6)
        controls = ttk.Frame(self.root)
        controls.pack(fill='x', padx=8)
        self.control_buttons = {}
        for label, command in [('S Session', 'ENABLE'), ('A Arm', 'ARM'), ('T Takeoff', 'TAKEOFF'), ('Space Hold', 'HOLD'), ('L Land', 'LAND'), ('E Emergency latch', 'EMERGENCY'), ('D Grounded disarm', 'DISARM'), ('Q Safe quit', 'QUIT')]:
            button = ttk.Button(controls, text=label, command=lambda c=command: self.flight(c))
            button.pack(side='left', padx=2)
            self.control_buttons[command] = button
        mode_controls = ttk.Frame(self.root)
        mode_controls.pack(fill='x', padx=8)
        ttk.Label(mode_controls, text='Operating mode (select before connection):').pack(side='left')
        selector = ttk.Combobox(mode_controls, textvariable=self.mode, values=('autonomous', 'manual_stabilized'), state='readonly', width=20)
        selector.pack(side='left')
        selector.bind('<<ComboboxSelected>>', self.select_mode)
        ttk.Button(mode_controls, text='Connect flight', command=self.connect_flight).pack(side='left')
        ttk.Button(mode_controls, text='Disconnect flight (disarmed)', command=self.disconnect_flight).pack(side='left')
        self.sensitivity = tk.StringVar(value=str(self.manual_input.sensitivity))
        self.throttle_rate = tk.StringVar(value=str(self.manual_input.throttle_rate))
        ttk.Label(mode_controls, text='Stick fraction / throttle rate:').pack(side='left')
        ttk.Entry(mode_controls, textvariable=self.sensitivity, width=5).pack(side='left')
        ttk.Entry(mode_controls, textvariable=self.throttle_rate, width=5).pack(side='left')
        ttk.Button(mode_controls, text='Save sensitivity', command=self.save_manual_preferences).pack(side='left')
        self.manual_status = tk.StringVar(value='')
        ttk.Label(self.root, textvariable=self.manual_status, wraplength=1200).pack(fill='x', padx=8)
        self.bindings = tk.StringVar()
        ttk.Label(self.root, textvariable=self.bindings, wraplength=1200).pack(fill='x', padx=8)
        self.configure_mode()
        self.notice_label = ttk.Label(self.root, textvariable=self.notice, wraplength=1210)
        self.notice_label.pack(fill='x', padx=8, pady=5)
        self.tabs = ttk.Notebook(self.root)
        self.tabs.pack(fill='both', expand=True)
        self.pages = {}
        for title in ('Connection', 'Flight dashboard', 'Stereo calibration', 'Diagnostics', 'Hardware & commissioning', 'Readiness', 'Sessions'):
            outer = ttk.Frame(self.tabs)
            canvas = tk.Canvas(outer, highlightthickness=0)
            scrollbar = ttk.Scrollbar(outer, orient='vertical', command=canvas.yview)
            canvas.configure(yscrollcommand=scrollbar.set)
            scrollbar.pack(side='right', fill='y')
            canvas.pack(side='left', fill='both', expand=True)
            page = ttk.Frame(canvas)
            item = canvas.create_window((0, 0), window=page, anchor='nw')
            page.bind('<Configure>', lambda _, c=canvas: c.configure(scrollregion=c.bbox('all')))
            canvas.bind('<Configure>', lambda e, c=canvas, i=item: c.itemconfigure(i, width=e.width))
            self.tabs.add(outer, text=title)
            self.pages[title] = page
        self.connection_page()
        self.dashboard_page()
        self.calibration_page()
        self.diagnostics_page()
        self.commissioning_page()
        self.readiness_page()
        self.sessions_page()
        self.root.protocol('WM_DELETE_WINDOW', lambda: self.flight('QUIT'))
        self.root.bind('<KeyPress>', self.keyboard)
        self.root.bind('<KeyRelease>', self.key_release)
        self.root.bind('<FocusOut>', self.focus_lost)
        self.root.bind('<Configure>', self.resize_monitor)
        self.tabs.bind('<<NotebookTabChanged>>', self.tab_changed)
        self.tick_id = self.root.after(50, self.tick)

    def save_manual_preferences(self):
        from robotics_tools.control.manual import ManualPilotInput
        try:
            validated = ManualPilotInput(float(self.sensitivity.get()), float(self.throttle_rate.get()))
            if self.connection.enabled:
                raise ValueError('Save input sensitivity before authorizing the pilot session')
            path = getattr(self.args, 'manual_preferences', Path.home()/'.config/drone/manual.json')
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_suffix('.tmp')
            temporary.write_text(json.dumps({'sensitivity': validated.sensitivity, 'throttle_rate': validated.throttle_rate}))
            temporary.replace(path)
            self.manual_input = validated
            self.notice.set('Sensitivity saved; throttle and session state are never persisted')
        except (ValueError, OSError) as error:
            self.notice.set(str(error))

    def configure_mode(self):
        manual = self.mode.get() == 'manual_stabilized'
        from robotics_tools.control.manual import ManualPilotInput
        self.bindings.set(ManualPilotInput.BINDINGS if manual else 'S session | A arm | T takeoff | Space hold | L land | E emergency | D grounded disarm | Q safe exit')
        for command in ('TAKEOFF', 'HOLD', 'LAND'):
            self.control_buttons[command].configure(state='disabled' if manual else 'normal')
        self.control_buttons['DISARM'].configure(text='D Touchdown / disarm' if manual else 'D Grounded disarm')

    def select_mode(self, _=None):
        if self.connection.started:
            self.mode.set(getattr(self.connection, 'mode', 'autonomous'))
            self.notice.set('Disconnect while disarmed before changing mode; select the same mode on the Pi')
            return
        self.manual_input.neutral()
        self.manual_input.throttle = 0.
        self.connection.manual_sample = None
        self.connection.mode = self.mode.get()
        self.args.mode = self.mode.get()
        if self.worker:
            self.worker.terminate()
            self.worker.join(timeout=1)
            self.worker = None
        self.configure_mode()

    def connect_flight(self):
        if len(self.connection.key) < 32:
            self.notice.set('Load the owner-only shared operator key in Connection first')
            return
        self.connection.started = True
        self.notice.set('Connecting flight telemetry; S separately authorizes pilot commands')

    def disconnect_flight(self):
        drone = self.connection.status.get('status', {})
        if self.connection.started and (time.monotonic()-self.connection.last_reply >= .4 or drone.get('armed') is not False):
            self.notice.set('Disconnect requires current controller-confirmed disarmed status')
            return
        self.manual_input.neutral()
        self.connection.disconnect()
        self.notice.set('Flight disconnected; reconnect then S to authorize again')

    def focus_lost(self, _=None):
        # Defer until Tk has transferred focus; internal button focus is harmless.
        self.root.after_idle(self.check_focus)

    def check_focus(self):
        focused = self.root.focus_get()
        if focused is None or focused.winfo_class() in ('Entry', 'TEntry', 'Text', 'TCombobox', 'Listbox'):
            self.manual_input.neutral()

    def key_release(self, event):
        key = event.keysym.lower()
        if key in self.release_jobs:
            self.root.after_cancel(self.release_jobs.pop(key))
        self.release_jobs[key] = self.root.after_idle(lambda: self.finish_release(key))

    def finish_release(self, key):
        self.release_jobs.pop(key, None)
        self.manual_input.release(key)

    def toggle_hand(self):
        if self.mode.get() != 'manual_stabilized':
            self.notice.set('Manual hand directions require manual_stabilized mode')
            return
        if self.manual_input.hand_enabled:
            self.manual_input.neutral()
        else:
            self.start_webcam()
            self.manual_input.hand_sample(self.latest_sample, time.monotonic())
            self.manual_input.hand_enabled = self.manual_input.hand is not None
            self.notice.set('Hand directions enabled; throttle stays on keyboard' if self.manual_input.hand_enabled else 'Show a straight index finger to the webcam, then press H again')

    def entry(self, parent, row, label, default, width=55):
        self.ttk.Label(parent, text=label).grid(row=row, column=0, sticky='w', padx=5, pady=2)
        variable = self.tk.StringVar(value=str(default))
        self.ttk.Entry(parent, textvariable=variable, width=width).grid(row=row, column=1, sticky='ew', padx=5)
        return variable

    def text(self, parent, height=12):
        frame = self.ttk.Frame(parent)
        frame.pack(fill='both', expand=True)
        value = self.tk.Text(frame, height=height, wrap='word')
        scroll = self.ttk.Scrollbar(frame, command=value.yview)
        value.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        value.pack(fill='both', expand=True)
        return value

    def show(self, widget, value):
        rendered = value if isinstance(value, str) else json.dumps(value, indent=2, allow_nan=False)
        if self.displayed_text.get(str(widget)) == rendered:
            return
        top = widget.index('@0,0')
        widget.delete('1.0', 'end')
        widget.insert('end', rendered)
        widget.yview(top)
        self.displayed_text[str(widget)] = rendered

    def call(self, command, callback=None, **values):
        try:
            request = self.maintenance.request(command, **values)
            if callback is None:
                callback = (lambda _: None) if command == 'view' else (
                    lambda _: self.notice.set(f'Maintenance: {command} acknowledged. Results appear below; aircraft state requires controller telemetry.'))
            self.callbacks[request] = callback
            return request
        except (ValueError, queue.Full) as error:
            self.notice.set(str(error) or 'Maintenance request queue is full; wait for pending results before retrying')

    def connection_page(self):
        page = self.pages['Connection']
        form = self.ttk.Frame(page)
        form.pack(fill='x')
        self.ssh = self.entry(form, 0, 'SSH destination (key authentication)', self.args.ssh_host or self.args.host)
        self.container = self.entry(form, 1, 'Existing onboard container', 'robotics-preview')
        self.repository = self.entry(form, 2, 'Pi source checkout (for preview lifecycle)', '~/Autonomous-Drone-Tracking-System')
        self.config_target = self.tk.StringVar(value='/var/lib/robotics/config/hardware.yaml')
        self.ttk.Label(form, text='Measured configuration target').grid(row=3, column=0, sticky='w')
        self.ttk.Combobox(form, textvariable=self.config_target, values=('/var/lib/robotics/config/hardware.yaml', '/var/lib/robotics/config/physical_flight.yaml'), state='readonly', width=55).grid(row=3, column=1)
        self.key_path = self.entry(form, 4, 'Local shared operator key (owner-only)', self.args.key_file)
        self.ttk.Button(form, text='Load flight credential', command=self.load_credential).grid(row=4, column=2)
        self.ttk.Label(page, text=f'Flight UDP: {self.args.host}:{self.args.port}. SSH host identity must already be trusted. Maintenance grants no flight authority.').pack(anchor='w', padx=5)
        actions = self.ttk.Frame(page)
        actions.pack(fill='x', pady=8)
        self.ttk.Button(actions, text='Connect / reconnect maintenance', command=self.connect).pack(side='left')
        self.ttk.Button(actions, text='Start saved acquisition', command=lambda: self.preview_lifecycle('saved')).pack(side='left')
        self.ttk.Button(actions, text='Stop acquisition-only preview', command=lambda: self.preview_lifecycle(False)).pack(side='left')
        self.ttk.Button(actions, text='Start calibrated diagnostics', command=lambda: self.preview_lifecycle('perception')).pack(side='left')
        self.ttk.Button(page, text='Start integrated read-only diagnostics (saved cameras + MSP)', command=lambda: self.preview_lifecycle('integrated')).pack(anchor='w')
        self.connection_text = self.text(page)
        self.show(self.connection_text, '1. Verify SSH key access and trusted host identity.\n2. Enter measured persistent camera identities in Stereo calibration.\n3. Start acquisition-only preview, then connect maintenance.\n4. For production diagnostics select the existing production container instead. No second camera owner is started.\n5. Start the webcam independently from the Flight dashboard. A missing pointing reference never prevents calibration or diagnostics.\n6. Operator session, arm and takeoff remain separate authorized requests.\n\nSource/image/container revision: use Pi deployment status; maintenance hello reports configuration revision.\nSensing restriction: forward stereo provides no surrounding turning/braking-volume guarantee.')

    def connect(self):
        try:
            request = self.maintenance.connect(self.ssh.get(), self.container.get(), self.config_target.get())
            self.callbacks.clear()
            self.active_monitor_selection = None
            def initialized(result):
                self.show(self.connection_text, result)
                self.notice.set('Authenticated maintenance connected; no flight session enabled')
                self.select_visible_products()
                self.load_configuration()
            self.callbacks[request] = initialized
            self.notice.set('Connecting authenticated SSH maintenance; no flight session enabled')
        except (ValueError, OSError) as error:
            self.notice.set(str(error))

    def preview_lifecycle(self, start):
        try:
            settings = self.acquisition_settings() if start is True else None
            destination = self.ssh.get()
            if not destination or destination.startswith('-') or any(c.isspace() for c in destination):
                raise ValueError('Enter SSH user@Pi-host')
            repository = self.repository.get()
            if repository.startswith('~/'):
                repository = '${HOME}/' + shlex.quote(repository[2:])
            else:
                repository = shlex.quote(repository)
            args = ['bash', 'scripts/pi_deploy.sh', {'saved': 'preview-saved', 'perception': 'perception', 'integrated': 'integrated-preview'}[start]] if isinstance(start, str) else ['bash', 'scripts/pi_deploy.sh', 'preview', str(settings['width']), str(settings['height']), str(settings['fps']), settings['pixel_format']] if start else ['bash', 'scripts/pi_deploy.sh', 'preview-stop']
            identities = ['LEFT_CAMERA_DEVICE='+self.capture_values['left_camera_id'].get(), 'RIGHT_CAMERA_DEVICE='+self.capture_values['right_camera_id'].get()] if start is True else []
            command = 'cd ' + repository + ' && ' + shlex.join(['env', *identities, *args])
            self.notice.set('Starting provisional calibrated diagnostics…' if start == 'perception' else 'Starting acquisition-only preview…' if start else 'Stopping camera diagnostics…')
            def action():
                try:
                    result = subprocess.run(['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', destination, command], capture_output=True, text=True, timeout=30)
                    self.maintenance.events.put({'local': result.stdout[-2000:] if result.returncode == 0 else result.stderr[-2000:]}, timeout=1)
                except Exception as error:
                    self.maintenance.events.put({'local': str(error)}, timeout=1)
            threading.Thread(target=action, daemon=True).start()
        except (ValueError, TypeError) as error:
            self.notice.set(str(error))

    def load_credential(self):
        from robotics_tools.control.protocol import read_key
        try:
            path = Path(self.key_path.get())
            if path.stat().st_mode & 0o077:
                raise ValueError('Operator credential must be owner-only (chmod 600)')
            self.connection.key = read_key(path)
            self.notice.set('Credential loaded; no flight session enabled. S requests a session separately.')
        except (ValueError, OSError) as error:
            self.notice.set(str(error))

    def dashboard_page(self):
        page = self.pages['Flight dashboard']
        metrics = self.ttk.Frame(page)
        metrics.pack(fill='x', padx=4)
        self.telemetry = {}
        self.telemetry_labels = {}
        for index, title in enumerate(('Connection', 'Mode', 'Authorization', 'Armed', 'Actuator output', 'Battery / UPS',
                                       'Altitude (map Z)', 'Speed', 'Heading (map yaw)', 'UDP round trip', 'Telemetry age', 'Operation elapsed')):
            tile = self.ttk.Frame(metrics, padding=3)
            tile.grid(row=index//6, column=index%6, sticky='nsew')
            metrics.columnconfigure(index%6, weight=1, uniform='telemetry')
            self.ttk.Label(tile, text=title, font=('', 9)).pack(anchor='w')
            value = self.tk.StringVar(value='Unavailable')
            label = self.ttk.Label(tile, textvariable=value, font=('', 11, 'bold'))
            label.pack(anchor='w')
            self.telemetry[title], self.telemetry_labels[title] = value, label
        self.monitor = self.ttk.Frame(page)
        self.monitor.pack(fill='both', expand=True, padx=4)
        self.monitor.columnconfigure(0, weight=1, uniform='monitor')
        self.monitor.columnconfigure(1, weight=1, uniform='monitor')
        webcam_panel, webcam_images = self.image_panel(self.monitor, 'Operator webcam / pointing intent', count=1)
        webcam_panel.grid(row=0, column=0, sticky='nsew', padx=(0, 3), pady=2)
        self.webcam = webcam_images[0]
        self.tracking_status = self.tk.StringVar(value='Webcam stopped • pointing unavailable')
        self.tracking_label = self.ttk.Label(webcam_panel, textvariable=self.tracking_status, wraplength=540)
        self.tracking_label.pack(fill='x')
        forward = self.ttk.LabelFrame(self.monitor, text='Forward perception — read only')
        forward.grid(row=0, column=1, sticky='nsew', pady=2)
        selection = self.ttk.Combobox(forward, textvariable=self.dashboard_view,
            values=('raw', 'rectified', 'depth', 'disparity', 'none'), state='readonly', width=14)
        selection.pack(anchor='w')
        selection.bind('<<ComboboxSelected>>', lambda _: self.select_visible_products())
        _, self.forward_images = self.image_panel(forward, '', framed=False)
        self.forward_status = self.tk.StringVar(value='Maintenance stream unavailable')
        self.forward_label = self.ttk.Label(forward, textvariable=self.forward_status, wraplength=540)
        self.forward_label.pack(fill='x')
        spatial = self.ttk.LabelFrame(self.monitor, text='Map XY / estimated pose / planned trajectory')
        spatial.grid(row=1, column=0, sticky='nsew', padx=(0, 3), pady=2)
        self.dashboard_spatial = self.spatial_panel(spatial, height=170)
        health = self.ttk.LabelFrame(self.monitor, text='Health / recovery / observed events')
        health.grid(row=1, column=1, sticky='nsew', pady=2)
        self.health_status = self.tk.StringVar(value='Camera / perception / localization / controller: unavailable')
        self.health_label = self.ttk.Label(health, textvariable=self.health_status, wraplength=540, justify='left')
        self.health_label.pack(fill='x', padx=4)
        self.events = self.tk.Listbox(health, height=4, font=('', 9), exportselection=False)
        self.events.pack(fill='both', expand=True, padx=4, pady=3)
        self.navigation_status = self.tk.StringVar(value='Navigation: unavailable')
        navigation_label = self.ttk.Label(page, textvariable=self.navigation_status, wraplength=1160)
        navigation_label.pack(fill='x', padx=4)
        self.full_width_labels.append(navigation_label)
        self.evidence_status = self.tk.StringVar(value='No current observations. Map Z is an estimate, not AGL. Operation time is not verified flight time.')
        evidence_label = self.ttk.Label(page, textvariable=self.evidence_status, wraplength=1160, foreground='#686868', font=('', 9))
        evidence_label.pack(fill='x', padx=4)
        self.full_width_labels.append(evidence_label)
        actions = self.ttk.Frame(page)
        actions.pack(fill='x')
        self.ttk.Button(actions, text='Start webcam / hand tracking', command=self.start_webcam).pack(side='left')
        self.ttk.Button(actions, text='H hand control on/off', command=self.toggle_hand).pack(side='left')
        self.ttk.Button(actions, text='Pointing reference…', command=lambda: self.toggle_panel(self.reference_panel)).pack(side='left')
        self.ttk.Button(actions, text='Detailed status…', command=lambda: self.toggle_panel(self.dashboard_details)).pack(side='left')
        self.reference_panel = self.ttk.Frame(page)
        axis_controls = self.ttk.Frame(self.reference_panel)
        axis_controls.pack(fill='x')
        for axis in range(3):
            self.ttk.Button(axis_controls, text='Capture reference +'+ 'XYZ'[axis], command=lambda a=axis: self.worker_command({'command': 'axis', 'axis': a})).pack(side='left')
        self.ttk.Button(axis_controls, text='Save measured pointing reference', command=self.save_reference).pack(side='left')
        ref = self.ttk.Frame(self.reference_panel)
        ref.pack(fill='x')
        self.reference_frame = self.entry(ref, 0, 'Commissioned map reference ID', '')
        self.reference_error = self.entry(ref, 1, 'Measured alignment uncertainty (degrees)', '')
        self.ttk.Label(self.reference_panel, text='Point along independently measured map +X/+Y/+Z. Capturing inhibits pointing. Reference expires after 30 minutes.').pack(anchor='w')
        self.dashboard_details = self.ttk.Frame(page)
        self.dashboard = self.text(self.dashboard_details, height=7)

    def toggle_panel(self, panel):
        if panel.winfo_manager():
            panel.pack_forget()
        else:
            panel.pack(fill='x')

    def image_panel(self, parent, title, count=2, framed=True):
        panel = self.ttk.LabelFrame(parent, text=title) if framed else self.ttk.Frame(parent)
        if not framed:
            panel.pack(fill='both', expand=True)
        row = self.ttk.Frame(panel)
        row.pack(fill='both', expand=True)
        images = []
        for side in range(count):
            image = self.ttk.Label(row, text='Unavailable / stale', anchor='center')
            image.pack(side='left', expand=True)
            images.append(image)
        return panel, images

    def spatial_panel(self, parent, height=260):
        canvas = self.tk.Canvas(parent, width=600, height=height, background='#17222c', highlightthickness=0)
        canvas.pack(fill='both', expand=True)
        return canvas

    def start_webcam(self):
        if self.worker:
            if self.worker.is_alive():
                return
            self.worker.join(timeout=0)
        self.worker = self.context.Process(target=self.worker_target,
            args=(self.frames, self.output, self.args.calibration, self.args.camera, self.worker_commands, self.mode.get()), daemon=True)
        self.worker.start()
        self.notice.set('Webcam worker starting. Missing/expired reference inhibits pointing, while reference capture remains accessible.')

    def worker_command(self, command):
        if command.get('command') == 'axis' and self.connection.started:
            self.connection.request('HOLD')
        try:
            self.worker_commands.put_nowait(command)
        except queue.Full:
            self.notice.set('Webcam busy; wait for the current reference request')

    def save_reference(self):
        try:
            error = float(self.reference_error.get())
            if not self.reference_frame.get().strip() or not 0 < error < 15:
                raise ValueError('Enter commissioned map ID and independently measured alignment uncertainty between 0 and 15 degrees')
            self.worker_command({'command': 'save_reference', 'frame_id': self.reference_frame.get(), 'reference_error_deg': error})
        except ValueError as error:
            self.notice.set(str(error))

    def calibration_page(self):
        page = self.pages['Stereo calibration']
        settings_area = self.ttk.LabelFrame(page, text='Acquisition and measured checkerboard configuration')
        settings_area.pack(fill='x')
        form = self.ttk.Frame(settings_area)
        self.calibration_form = form
        self.ttk.Button(settings_area, text='Show / hide settings', command=lambda: self.toggle_panel(form)).pack(anchor='w')
        form.pack(fill='x')
        self.capture_values = {}
        defaults = {'left_camera_id': '/dev/v4l/by-path/platform-xhci-hcd.0-usb-0:1:1.0-video-index0',
                    'right_camera_id': '/dev/v4l/by-path/platform-xhci-hcd.1-usb-0:1:1.0-video-index0',
                    'columns': '9', 'rows': '6', 'square_m': '', 'width': '640', 'height': '480',
                    'fps': '20', 'pixel_format': 'MJPG', 'required_count': '20',
                    'pair_tolerance_s': '.005', 'minimum_sharpness': '40', 'minimum_coverage': '.04',
                    'maximum_clipped_fraction': '.35', 'minimum_pose_distance': '.04'}
        defaults['maximum_rectification_rms_px'] = '1.0'
        # Two-column form keeps previews and capture controls visible on a laptop.
        for index, (name, default) in enumerate(defaults.items()):
            column, row = divmod(index, 8)
            self.ttk.Label(form, text=name).grid(row=row, column=column*2, sticky='w')
            variable = self.tk.StringVar(value=default)
            self.ttk.Entry(form, textvariable=variable, width=65 if name.endswith('id') else 16).grid(row=row, column=column*2+1, sticky='ew')
            self.capture_values[name] = variable
        instruction = self.ttk.Label(form, text='Columns/rows are INNER CORNERS, not printed squares. Measure several actual printed squares with a ruler, divide by their count, convert mm ÷ 1000 to metres. Camera names shown are historical; verify ordering.', wraplength=1160)
        instruction.grid(row=8, column=0, columnspan=4, sticky='ew')
        self.full_width_labels.append(instruction)
        naming = self.ttk.Frame(page)
        naming.pack(fill='x')
        self.dataset_name = self.entry(naming, 0, 'Persistent dataset name (resume uses recorded settings)', 'checkerboard')
        actions = self.ttk.Frame(page)
        actions.pack(fill='x', pady=3)
        self.calibration_buttons = {}
        for index, (label, action) in enumerate([('Create dataset', self.create_dataset), ('Resume dataset', self.resume_dataset), ('Import CLI dataset', self.import_dataset), ('Live stereo', self.live_stereo),
                              ('Persist camera settings', self.persist_camera_settings),
                              ('Resume capture', lambda: self.call('resume')), ('Capture pair', self.capture_pair),
                              ('Auto capture', lambda: self.call('auto', enabled=True)), ('Pause', lambda: self.call('pause')),
                              ('Cancel / preserve', lambda: self.call('cancel')), ('Run calibration', lambda: self.call('calibrate')),
                              ('Persist selected calibration', lambda: self.call('activate'))]):
            button = self.ttk.Button(actions, text=label, command=action)
            button.grid(row=index//6, column=index%6, sticky='ew', padx=1)
            self.calibration_buttons[label] = button
        indicators = self.ttk.Frame(page)
        indicators.pack(fill='x', padx=5, pady=3)
        self.board_quality = [self.tk.StringVar(value=side+': preview only — configure a dataset for target assessment') for side in ('Left', 'Right')]
        self.board_quality_labels = []
        for column, value in enumerate(self.board_quality):
            label = self.ttk.Label(indicators, textvariable=value, wraplength=550, justify='left')
            label.grid(row=0, column=column, sticky='ew', padx=4)
            indicators.columnconfigure(column, weight=1)
            self.board_quality_labels.append(label)
        self.pair_quality = self.tk.StringVar(value='Host receipt pairing: unavailable')
        self.capture_quality = self.tk.StringVar(value='Next capture: unavailable')
        self.last_capture = self.tk.StringVar(value='No capture requested')
        pair_label = self.ttk.Label(page, textvariable=self.pair_quality, wraplength=1160)
        pair_label.pack(fill='x', padx=6)
        self.capture_quality_label = self.ttk.Label(page, textvariable=self.capture_quality, wraplength=1160)
        self.capture_quality_label.pack(fill='x', padx=6)
        last_capture_label = self.ttk.Label(page, textvariable=self.last_capture, wraplength=1160)
        last_capture_label.pack(fill='x', padx=6)
        self.full_width_labels.extend((pair_label, self.capture_quality_label, last_capture_label))
        progress = self.ttk.Frame(page)
        progress.pack(fill='x', padx=6)
        self.capture_progress = self.tk.StringVar(value='No dataset loaded')
        self.ttk.Label(progress, textvariable=self.capture_progress).pack(side='left')
        self.capture_bar = self.ttk.Progressbar(progress, mode='determinate', maximum=20)
        self.capture_bar.pack(side='left', fill='x', expand=True, padx=8)
        previews, self.stereo = self.image_panel(page, 'Left camera / Right camera — live overlays or explicitly inspected pair')
        previews.pack(fill='x')
        bottom = self.ttk.Frame(page)
        bottom.pack(fill='both', expand=True)
        pairs = self.ttk.Frame(bottom)
        pairs.pack(side='left', fill='y')
        self.pairs = self.tk.Listbox(pairs, height=5, width=25)
        self.pairs.pack(fill='y', expand=True)
        self.ttk.Button(pairs, text='Inspect selected pair', command=self.inspect_pair).pack()
        self.ttk.Button(pairs, text='Delete / replace selected', command=self.delete_pair).pack()
        self.calibration_status = self.text(bottom, height=4)

    def capture_settings(self):
        integers = ('columns', 'rows', 'width', 'height', 'required_count')
        strings = ('left_camera_id', 'right_camera_id', 'pixel_format')
        return CaptureSettings(**{name: int(var.get()) if name in integers else var.get() if name in strings else float(var.get()) for name, var in self.capture_values.items()})

    def acquisition_settings(self):
        values = {key: self.capture_values[key].get() for key in
                  ('left_camera_id', 'right_camera_id', 'width', 'height', 'fps', 'pixel_format')}
        for key in ('width', 'height'):
            values[key] = int(values[key])
        values['fps'] = float(values['fps'])
        return validate_acquisition_settings(values)

    def create_dataset(self):
        from dataclasses import asdict
        try:
            self.call('dataset', lambda _: self.calibration_form.pack_forget(),
                      settings=asdict(self.capture_settings()), name=self.dataset_name.get())
            self.call('view', view='raw')
        except ValueError as error:
            self.notice.set(str(error))

    def capture_pair(self):
        self.last_capture.set('Capture requested — waiting for backend acceptance')
        def result(quality):
            self.last_capture.set('Last capture: ACCEPTED and persisted' if quality.get('accepted') else
                                  'Last capture: REJECTED — '+'; '.join(quality.get('reasons', [])))
        request = self.call('capture', result)
        if request is None:
            self.last_capture.set('Capture not submitted — '+self.notice.get())
        else:
            self.capture_request = request

    def persist_camera_settings(self):
        from dataclasses import asdict
        try:
            self.call('configure_acquisition', settings=asdict(self.capture_settings()))
        except ValueError as error:
            self.notice.set(str(error))

    def resume_dataset(self):
        def loaded(result):
            for name, value in result['settings'].items():
                self.capture_values[name].set(str(value))
            self.notice.set('Dataset restored with original acquisition settings; resume capture when both previews are current')
            self.calibration_form.pack_forget()
        self.call('resume_dataset', loaded, name=self.dataset_name.get())
        self.call('view', view='raw')

    def import_dataset(self):
        from dataclasses import asdict
        try:
            self.call('import_dataset', name=self.dataset_name.get(), settings=asdict(self.capture_settings()))
        except ValueError as error:
            self.notice.set(str(error))

    def selected_pair(self):
        selected = self.pairs.curselection()
        return self.pair_ids[selected[0]] if selected else None

    def inspect_pair(self):
        pair = self.selected_pair()
        if pair:
            def inspected(result):
                self.inspecting_pair = True
                self.display_images(self.stereo, result['images'], 'recorded')
                self.notice.set('Recorded pair '+pair[:12]+'; press Live stereo to return to current acquisition')
            self.call('inspect_pair', inspected, pair=pair)

    def live_stereo(self):
        self.inspecting_pair = False
        self.calibration_form.pack_forget()
        self.call('view', view='raw')

    def delete_pair(self):
        pair = self.selected_pair()
        if pair:
            self.call('delete', pair=pair)

    def diagnostics_page(self):
        page = self.pages['Diagnostics']
        actions = self.ttk.Frame(page)
        actions.pack(fill='x')
        for view in ('raw', 'rectified', 'disparity', 'depth', 'spatial', 'none'):
            self.ttk.Button(actions, text=view.title(), command=lambda v=view: self.select_diagnostic_view(v)).pack(side='left')
        self.ttk.Label(page, text='Read-only production outputs. Only selected image/cloud products subscribe; stale measurements disappear. Cloud view is map XY; forward coverage remains limited.').pack(fill='x')
        previews, self.diagnostic_images = self.image_panel(page, 'Selected production view')
        previews.pack(fill='x')
        self.spatial_canvas = self.spatial_panel(page)
        self.diagnostic_images[0].bind('<Button-1>', self.depth_click)
        distance = self.ttk.Frame(page)
        distance.pack(fill='x')
        self.reference_distance = self.entry(distance, 0, 'Independent reference target distance (m); select Depth and click target', '')
        reference = self.ttk.Frame(page)
        reference.pack(fill='x')
        self.reference_axis = self.tk.StringVar(value='x')
        self.ttk.Label(reference, text='Mount reference: positive FLU translation / right-handed rotation').pack(side='left')
        self.ttk.Combobox(reference, textvariable=self.reference_axis, values=('x', 'y', 'z', 'roll', 'pitch', 'yaw'), state='readonly', width=6).pack(side='left')
        for action in ('begin', 'finish'):
            self.ttk.Button(reference, text=action.title()+' reference', command=lambda a=action: self.call('mount_reference',
                self.show_reference_result,
                action=a, axis=self.reference_axis.get())).pack(side='left')
        self.ground_summary = self.tk.StringVar(value='Stereo ground: unavailable')
        self.ttk.Label(page, textvariable=self.ground_summary, wraplength=1100).pack(fill='x')
        self.diagnostic_text = self.text(page)

    def show_reference_result(self, result):
        self.reference_result = result
        self.notice.set(result.get('guidance', 'Reference recorded'))

    def depth_click(self, event):
        try:
            image_size = self.photos.get('depth_original')
            if not image_size or self.maintenance.snapshot.get('view') != 'depth':
                return
            # Diagnostic thumbnails use a known 560x260 bounding box preserving aspect.
            width, height, shown_width, shown_height = image_size
            def sampled(result):
                self.depth_result = result
                self.notice.set(f'Depth reference {result["expected_m"]:.3f} m; measured {result["measured_m"]:.3f} m; error {result["error_m"]:+.3f} m. Evidence persisted.')
            self.call('depth_sample', sampled,
                x=int(event.x * width / shown_width), y=int(event.y * height / shown_height), expected_m=float(self.reference_distance.get()))
        except ValueError:
            self.notice.set('Enter a positive independently measured target distance in metres, then click the depth target')

    def commissioning_page(self):
        page = self.pages['Hardware & commissioning']
        actions = self.ttk.Frame(page)
        actions.pack(fill='x')
        self.condition = self.tk.StringVar(value=next(iter(EVIDENCE_FIELDS)))
        box = self.ttk.Combobox(actions, textvariable=self.condition, values=list(EVIDENCE_FIELDS), state='readonly', width=30)
        box.pack(side='left')
        box.bind('<<ComboboxSelected>>', lambda _: self.evidence_guidance.set(EVIDENCE_FIELDS[self.condition.get()]))
        self.kind = self.tk.StringVar(value='manually_measured')
        self.ttk.Combobox(actions, textvariable=self.kind, values=EVIDENCE_KINDS, state='readonly', width=30).pack(side='left')
        self.ttk.Button(actions, text='Record measurement', command=self.record_evidence).pack(side='left')
        self.evidence_guidance = self.tk.StringVar(value=EVIDENCE_FIELDS[self.condition.get()])
        self.ttk.Label(page, textvariable=self.evidence_guidance, wraplength=1180).pack(fill='x')
        form = self.ttk.Frame(page)
        form.pack(fill='x')
        self.evidence_value = self.entry(form, 0, 'Measured value (JSON; include units and acceptance criteria)', '')
        self.evidence_note = self.entry(form, 1, 'Measurement method / physical evidence reference', '')
        self.ttk.Label(page, text='Records never authorize output. Native Cleanflight commissioning and independent recovery remain separate gates. Unverified assumptions never pass physical readiness.').pack(fill='x')
        self.ttk.Button(page, text='Load measured production configuration', command=self.load_configuration).pack(anchor='w')
        self.ttk.Button(page, text='Prepare stereo flight configuration from saved hardware (preview only; output stays disabled)',
            command=lambda: self.call('prepare_physical_config', lambda result: self.notice.set(json.dumps(result)))).pack(anchor='w')
        self.parameter_tree = self.ttk.Treeview(page, columns=('value',), height=8)
        self.parameter_tree.heading('#0', text='Subsystem / existing parameter')
        self.parameter_tree.heading('value', text='Persisted measured value')
        self.parameter_tree.pack(fill='x')
        self.parameter_tree.bind('<<TreeviewSelect>>', self.select_parameter)
        edit = self.ttk.Frame(page)
        edit.pack(fill='x')
        self.parameter_value = self.entry(edit, 0, 'Selected parameter value (JSON; SI metres, radians, seconds)', '')
        self.ttk.Button(edit, text='Validate type and persist selected value', command=self.save_parameter).grid(row=0, column=2)
        self.parameter_hint = self.tk.StringVar(value='Select a parameter. Measure before entering values; native production launch performs full safety validation on restart.')
        self.ttk.Label(page, textvariable=self.parameter_hint, wraplength=1180).pack(fill='x')
        self.ttk.Label(page, text='Advanced YAML editor (ordinary measurements can use the parameter table above)').pack(anchor='w')
        self.configuration = self.text(page, height=6)
        self.ttk.Button(page, text='Validate acquisition and persist configuration (preview only)', command=lambda: self.call('save_config', text=self.configuration.get('1.0', 'end'))).pack(anchor='w')

    def load_configuration(self):
        import yaml
        def loaded(result):
            self.show(self.configuration, result['text'])
            self.parameter_tree.delete(*self.parameter_tree.get_children())
            data = yaml.safe_load(result['text']) or {}
            camera = data.get('uvc_stereo', {}).get('ros__parameters', {})
            for field, parameter in (('left_camera_id', 'left_device'), ('right_camera_id', 'right_device'), ('width', 'width'), ('height', 'height'), ('fps', 'fps'), ('pixel_format', 'pixel_format')):
                if parameter in camera:
                    self.capture_values[field].set(str(camera[parameter]))
            for node, entry in data.items():
                if isinstance(entry, dict) and isinstance(entry.get('ros__parameters'), dict):
                    self.parameter_tree.insert('', 'end', iid=node, text=node)
                    for parameter, value in entry['ros__parameters'].items():
                        self.parameter_tree.insert(node, 'end', iid=node+'/'+parameter, text=parameter, values=(json.dumps(value),))
            self.notice.set('Loaded '+result['path']+' revision '+result['revision'][:16])
        self.call('config', loaded)

    def select_parameter(self, _):
        selected = self.parameter_tree.selection()
        if selected and '/' in selected[0]:
            node, parameter = selected[0].split('/', 1)
            self.parameter_value.set(self.parameter_tree.item(selected[0], 'values')[0])
            condition = ('camera_mount' if 'body_from' in parameter or 'mounting' in parameter else
                         'stereo_baseline' if 'baseline' in parameter else
                         'imu_timing_covariance' if any(key in parameter for key in ('variance', 'imu', 'bias')) else
                         'range_sensor' if node == 'range_sensor' else
                         'flight_envelope' if node == 'autonomy_pipeline' else
                         'controller_compatibility' if 'cleanflight' in node else
                         'camera_identity' if node == 'uvc_stereo' else 'platform_health')
            self.parameter_hint.set(EVIDENCE_FIELDS[condition]+' Changes require the displayed restart and native validation; setting a value does not verify it.')

    def save_parameter(self):
        selected = self.parameter_tree.selection()
        if not selected or '/' not in selected[0]:
            self.notice.set('Select a parameter row first')
            return
        try:
            value = json.loads(self.parameter_value.get())
            node, parameter = selected[0].split('/', 1)
            self.call('set_parameter', lambda result: (self.notice.set(json.dumps(result)), self.load_configuration()), node=node, parameter=parameter, value=value)
        except ValueError:
            self.notice.set('Enter valid JSON matching the existing parameter type; quote strings and use true/false for booleans')

    def record_evidence(self):
        try:
            value = json.loads(self.evidence_value.get())
            self.call('evidence', condition=self.condition.get(), value=value, kind=self.kind.get(), note=self.evidence_note.get())
        except ValueError:
            self.notice.set('Enter valid JSON: a number, quoted text, or object with measurement, units and evidence')

    def readiness_page(self):
        page = self.pages['Readiness']
        self.readiness_mode = self.tk.StringVar(value='calibration')
        self.ttk.Combobox(page, textvariable=self.readiness_mode, values=MODES, state='readonly').pack(anchor='w')
        self.ttk.Button(page, text='Evaluate current evidence', command=self.evaluate_readiness).pack(anchor='w')
        self.ttk.Label(page, text='Advisory evidence readiness is separate from native real-time authorization. Missing/stale observations are UNVERIFIED; no record clears a safety latch.').pack(fill='x')
        self.readiness_text = self.text(page)

    def evaluate_readiness(self):
        if self.mode.get() == 'manual_stabilized':
            current = time.monotonic()-self.connection.last_reply < .4
            self.show(self.readiness_text, {
                'mode': 'manual_stabilized', 'controller_status_current': current,
                'controller': self.connection.status.get('status', {}) if current else 'Connect flight telemetry',
                'operator_authorized': self.connection.enabled if current else False,
                'autonomous_requirements': 'not applicable; native receiver/ANGLE/authorization gates are authoritative',
            })
        else:
            self.call('readiness', lambda result: self.show(self.readiness_text, result), mode=self.readiness_mode.get())

    def sessions_page(self):
        page = self.pages['Sessions']
        actions = self.ttk.Frame(page)
        actions.pack(fill='x')
        self.ttk.Button(actions, text='Refresh onboard session history', command=lambda: self.call('history', lambda result: self.show(self.history, result))).pack(side='left')
        self.ttk.Button(actions, text='Export current onboard session', command=lambda: self.call('export', self.save_export)).pack(side='left')
        self.history = self.text(page)

    def save_export(self, result):
        from tkinter.filedialog import asksaveasfilename
        path = asksaveasfilename(defaultextension='.zip', initialfile='drone-diagnostics.zip')
        if path:
            Path(path).write_bytes(base64.b64decode(result['zip']))
            self.notice.set('Diagnostic session exported: '+path)

    def flight(self, command):
        if command == 'QUIT':
            # Maintenance-only sessions may close locally without creating a
            # flight session or sending commands to an unstarted gateway.
            if not self.connection.started:
                self.close()
                return
            self.connection.quitting = True
        if self.mode.get() == 'manual_stabilized' and command == 'DISARM':
            from tkinter import messagebox
            self.manual_input.neutral()
            if self.manual_input.throttle != 0:
                self.notice.set('Reduce throttle to zero with F before confirming touchdown and disarming')
                return
            self.connection.ground_confirmed = messagebox.askyesno('Confirm touchdown', 'Confirm the aircraft has physically landed and is stationary. Disarming in flight is unsafe.')
            if not self.connection.ground_confirmed:
                return
        if self.mode.get() == 'manual_stabilized' and command == 'EMERGENCY':
            self.manual_input.neutral()
            self.connection.manual_sample = None
        self.connection.request(command)
        self.notice.set('Requested '+command+'; acknowledgement and observed controller state remain separate')

    def keyboard(self, event):
        key = event.keysym.lower()
        if key in self.release_jobs:
            self.root.after_cancel(self.release_jobs.pop(key))
        if event.widget.winfo_class() in ('Entry', 'TEntry', 'Text', 'TCombobox', 'Listbox'):
            return
        if self.mode.get() == 'manual_stabilized':
            if self.manual_input.press(key):
                return 'break'
            if key == 'space':
                self.manual_input.neutral()
                return 'break'
            if key == 'h':
                self.toggle_hand()
                return 'break'
            commands = {'s': 'ENABLE', 'a': 'ARM', 'd': 'DISARM', 'e': 'EMERGENCY', 'q': 'QUIT'}
        else:
            commands = {'s': 'ENABLE', 'a': 'ARM', 't': 'TAKEOFF', 'space': 'HOLD', 'l': 'LAND', 'e': 'EMERGENCY', 'd': 'DISARM', 'q': 'QUIT'}
        if key in commands:
            self.flight(commands[key])
            return 'break'

    def tab_changed(self, _):
        self.select_visible_products()

    def select_diagnostic_view(self, view):
        self.diagnostic_view = view
        self.select_visible_products()

    def select_visible_products(self):
        if self.maintenance.process is None and not self.maintenance.received:
            return
        title = self.tabs.tab(self.tabs.select(), 'text')
        view = self.dashboard_view.get() if title == 'Flight dashboard' else (
            'raw' if title == 'Stereo calibration' else self.diagnostic_view if title == 'Diagnostics' else 'none')
        spatial = title == 'Flight dashboard' or view == 'spatial'
        assess_board = title == 'Stereo calibration'
        selection = (self.maintenance.generation, view, spatial, assess_board)
        if selection != self.active_monitor_selection:
            if self.call('view', view=view, spatial=spatial, assess_board=assess_board) is not None:
                self.active_monitor_selection = selection

    def monitor_height(self):
        return min(180, max(100, (self.root.winfo_height()-480)//2))

    def resize_monitor(self, event):
        if event.widget is not self.root:
            return
        self.critical_label.configure(wraplength=max(400, event.width-20))
        self.notice_label.configure(wraplength=max(400, event.width-20))
        for label in (self.tracking_label, self.forward_label, self.health_label):
            label.configure(wraplength=max(280, (event.width-50)//2))
        for label in self.full_width_labels:
            label.configure(wraplength=max(400, event.width-36))
        for label in self.board_quality_labels:
            label.configure(wraplength=max(280, (event.width-50)//2))

    def display(self, widget, image, key, bounds=(560, 260)):
        height, width = image.shape[:2]
        scale = min(bounds[0]/width, bounds[1]/height, 1.)
        shown_width, shown_height = max(1, int(width*scale)), max(1, int(height*scale))
        image = cv2.resize(image, (shown_width, shown_height))
        ok, encoded = cv2.imencode('.png', image, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            return
        photo = self.tk.PhotoImage(master=self.root, data=base64.b64encode(encoded).decode('ascii'), format='PNG')
        self.photos[key] = photo
        widget.configure(image=photo, text='')
        return width, height, shown_width, shown_height

    def display_images(self, widgets, images, label, bounds=(560, 260)):
        for index, widget in enumerate(widgets):
            if index < len(images) and images[index]:
                token = (images[index], bounds)
                if self.displayed_images.get(str(widget)) == token:
                    continue
                image = cv2.imdecode(np.frombuffer(base64.b64decode(images[index]), np.uint8), cv2.IMREAD_COLOR)
                if image is not None:
                    size = self.display(widget, image, str(id(widget)), bounds)
                    self.displayed_images[str(widget)] = token
                    if label == 'depth' and index == 0:
                        self.photos['depth_original'] = size
            else:
                widget.configure(image='', text='Unavailable / stale')
                self.displayed_images.pop(str(widget), None)

    @staticmethod
    def ordered_images(snapshot):
        images = snapshot.get('images', [])
        if not images or 'image_topics' not in snapshot:
            return images
        by_topic = dict(zip(snapshot['image_topics'], images))
        return [by_topic.get(topic) for topic in IMAGE_VIEWS.get(snapshot.get('view'), ())]

    @staticmethod
    def number(value):
        return float(value) if type(value) in (int, float) and math.isfinite(value) else None

    @staticmethod
    def vector(value):
        if isinstance(value, dict):
            value = [value.get(key) for key in ('x', 'y', 'z')]
        if not isinstance(value, (tuple, list)) or len(value) != 3:
            return None
        return value if all(OperatorApplication.number(v) is not None for v in value) else None

    @staticmethod
    def observation(snapshot, topic):
        entry = snapshot.get('observations', {}).get(topic, {})
        value = entry.get('value')
        generated = OperatorApplication.number(snapshot.get('remote_unix'))
        delay = max(0., time.time()-generated-snapshot.get('_clock_offset_s', 0)) if generated is not None else 0.
        age = OperatorApplication.number(entry.get('age_s'))
        maximum = 2. if topic.startswith('flight_controller/') else 1.
        if topic == 'planning/trajectory' and isinstance(value, dict):
            maximum = OperatorApplication.number(value.get('duration')) or 0.
        if topic != 'flight_controller/identity' and age is not None and age+delay > maximum:
            return {}
        return value if entry.get('valid') is True and isinstance(value, dict) and not value.get('invalid') else {}

    def update_dashboard(self, now, connected, status, drone, snapshot, visible):
        if getattr(self, 'mode', None) and self.mode.get() == 'manual_stabilized':
            self.update_manual_dashboard(now, connected, drone, visible)
            return
        unavailable = 'Unavailable'
        values = {key: unavailable for key in self.telemetry}
        values['Connection'] = ('UDP current' if connected else 'UDP stale/offline') + (' / Pi live' if snapshot else ' / Pi offline')
        if connected:
            values.update({'Mode': str(drone.get('mode', unavailable)),
                           'Authorization': 'Enabled' if self.connection.enabled else 'Not enabled',
                           'Armed': {True: 'YES', False: 'NO'}.get(drone.get('armed'), unavailable) if type(drone.get('armed')) is bool else unavailable,
                           'Actuator output': {True: 'ENABLED', False: 'INHIBITED'}.get(drone.get('hardware_output_enabled'), unavailable) if type(drone.get('hardware_output_enabled')) is bool else unavailable,
                           'Telemetry age': f'{max(0, now-self.connection.last_reply)*1000:.0f} ms'})
            latency = self.number(getattr(self.connection, 'round_trip_ms', None))
            if latency is not None and latency >= 0:
                values['UDP round trip'] = f'{latency:.1f} ms'
        position = self.vector(drone.get('position')) if connected and drone.get('localization_valid') is True else None
        velocity = self.vector(drone.get('velocity')) if connected and drone.get('localization_valid') is True else None
        estimate = self.observation(snapshot, 'perception/state_estimate')
        if not connected and estimate.get('valid') is True and estimate.get('header', {}).get('frame_id') == 'map':
            position, velocity = self.vector(estimate.get('position')), self.vector(estimate.get('velocity'))
        if position is not None:
            values['Altitude (map Z)'] = f'{position[2]:+.2f} m'
        if velocity is not None:
            values['Speed'] = f'{math.sqrt(sum(v*v for v in velocity)):.2f} m/s'
        attitude = self.vector(drone.get('rpy')) if connected and drone.get('sensors_available') is True else None
        if attitude is not None:
            values['Heading (map yaw)'] = f'{math.degrees(attitude[2]):+.1f}°'
        power = self.observation(snapshot, 'flight/onboard_health')
        voltage = self.number(drone.get('battery_voltage_v')) if connected and drone.get('battery_voltage_valid') is True else None
        if voltage is not None and voltage > 0:
            values['Battery / UPS'] = f'{voltage:.2f} V'
        elif self.number(power.get('ups_voltage_v')) is not None and power['ups_voltage_v'] > 0:
            values['Battery / UPS'] = f'UPS {power["ups_voltage_v"]:.2f} V'
        if self.operation_started is not None:
            elapsed = max(0, int(now-self.operation_started))
            values['Operation elapsed'] = f'{elapsed//60:02d}:{elapsed%60:02d}'
        for key, value in values.items():
            self.telemetry[key].set(value)
            self.telemetry_labels[key].configure(foreground='#686868' if value == unavailable else '#17222c')
        sample = self.latest_sample
        tracking = bool(sample and 0 <= now-sample[0] < .2 and sample[1] is not None and self.worker_status.get('tracking_detected', True))
        reference = bool(sample and self.number(sample[4]) is not None and sample[4] > time.time() and not self.worker_status.get('reference_error'))
        direction = ', '.join(f'{v:+.2f}' for v in sample[1]) if tracking and self.vector(sample[1]) else unavailable
        uncertainty = self.number(sample[3]) if tracking else None
        confidence = f'angular σ {math.degrees(uncertainty):.1f}°' if uncertainty is not None else 'confidence unavailable'
        self.tracking_status.set(f'{"TRACKING" if tracking else "TRACKING LOST / INVALID"} • direction {direction} • {confidence}\nReference: {"current" if reference else "missing / expired / invalid"} • {self.worker_status.get("reference", {}).get("message", "No reference capture active")}')
        diagnostics = self.observation(snapshot, 'perception/diagnostics').get('status', [])
        camera = next((s for s in diagnostics if s.get('name') == 'uvc_acquisition'), {})
        perception = next((s for s in diagnostics if s.get('name') == 'stereo_perception'), {})
        planner = self.observation(snapshot, 'planning/status')
        navigation = status.get('navigation') if connected else None
        if navigation is None:
            navigation = self.observation(snapshot, 'mission/status').get('detail', unavailable)
        recovery = status.get('landing_state', unavailable) if connected else unavailable
        self.health_status.set(f'Camera: {camera.get("message", unavailable)}\nPerception: {perception.get("message", unavailable)}\nLocalization: {drone.get("localization_valid", unavailable) if connected else estimate.get("valid", unavailable)} • Controller: {drone.get("connected", unavailable) if connected else unavailable}\nPlanning: {planner.get("detail", unavailable)}\nRecovery: {recovery} • UDP/Pi: {"current" if connected else "stale"}/{"current" if snapshot else "stale"}')
        self.navigation_status.set(f'Navigation: {navigation} | ACK: {self.connection.last_ack} | ARM/TAKEOFF availability is decided by native readiness ({drone.get("ready", unavailable)}).')
        simulated = drone.get('simulated') is True or any(s.get('hardware_id') == 'synthetic' for s in diagnostics)
        self.evidence_status.set(('SIMULATED observations — not physical evidence. ' if simulated else 'Reported/estimated observations; ACK is not physical execution. ') +
            'Map Z is not AGL; map yaw is not compass heading. Operation elapsed is not verified flight time. Forward sensing only.')
        event_state = {'UDP': 'current' if connected else 'stale/offline', 'Pi diagnostics': 'current' if snapshot else 'stale/offline',
                       'Mode (reported)': values['Mode'], 'Armed (reported)': values['Armed'],
                       'Navigation (reported)': str(navigation), 'Recovery (reported)': str(recovery), 'ACK': self.connection.last_ack,
                       'Tracking': 'valid' if tracking else 'lost/invalid', 'Fault (reported)': str(drone.get('blocked_reasons', unavailable))}
        changed = False
        for key, value in event_state.items():
            if self.last_event_state.get(key) != value:
                self.event_rows.append(f'{time.strftime("%H:%M:%S")} {key}: {value}')
                self.last_event_state[key] = value
                changed = True
        if changed:
            self.event_rows = self.event_rows[-64:]
            self.events.delete(0, 'end')
            for event in self.event_rows:
                self.events.insert('end', event)
            self.events.see('end')
        if visible:
            height = self.monitor_height()
            if self.webcam_frame is not None and now-self.last_frame < .5 and (sample is None or now-sample[0] < .5):
                if now-self.last_webcam_render >= .1:
                    self.display(self.webcam, self.webcam_frame, 'webcam', (520, height))
                    self.last_webcam_render = now
            else:
                self.webcam.configure(image='', text='Webcam unavailable / stale')
            if snapshot.get('view') == self.dashboard_view.get():
                self.display_images(self.forward_images, self.ordered_images(snapshot), 'dashboard', (260, height))
            else:
                self.display_images(self.forward_images, [], 'dashboard')
            self.forward_status.set(f'{self.dashboard_view.get().title()} • {"current production stream" if snapshot.get("images") else "unavailable / stale"} • host receipt timing, exposure sync unverified')
            if self.last_dashboard_received != (self.maintenance.received, bool(snapshot)):
                self.draw_spatial(snapshot.get('observations', {}), self.dashboard_spatial, snapshot.get('remote_unix'))
                self.last_dashboard_received = self.maintenance.received, bool(snapshot)
            if self.dashboard_details.winfo_manager():
                self.show(self.dashboard, {'controller': drone, 'pointing': self.latest_sample,
                    'reference_and_worker_status': self.worker_status, 'resources': snapshot.get('resources', {}),
                    'observations': snapshot.get('observations', {})})

    def update_manual_dashboard(self, now, connected, drone, visible):
        values = {'Connection': 'UDP current' if connected else 'Offline', 'Mode': 'manual_stabilized',
                  'Authorization': str(self.connection.enabled if connected else False),
                  'Armed': str(drone.get('armed', 'Unknown')), 'Actuator output': str(drone.get('hardware_output_enabled', 'Unknown')),
                  'Battery / UPS': str(drone.get('battery_voltage_v', 'Unavailable')),
                  'Telemetry age': f'{now-self.connection.last_reply:.2f} s' if connected else 'Stale'}
        for name, value in self.telemetry.items():
            value.set(values.get(name, 'Not applicable'))
        self.health_status.set(f'FC: {drone.get("connected", "unknown")} | identity: {drone.get("identity_verified", "unknown")}\nFirmware: {drone.get("firmware_variant", "unavailable")} {drone.get("firmware", "unavailable")} / {drone.get("controller_board", "unavailable")} API: {drone.get("api", "unavailable")}\nANGLE confirmed: {drone.get("angle_mode", "unknown")} | attitude R/P/Y radians: {drone.get("rpy", "unavailable")}\nFault: {drone.get("blocked_reasons", "No current telemetry")}\nPower/thermal healthy: {drone.get("onboard_healthy", "unavailable")}')
        self.navigation_status.set(f'Request ACK: {self.connection.last_ack} | RC transmitting: {drone.get("receiver_transmitting", False)} | wire channels: {drone.get("transmitted_channels", "unavailable")} | receiver readback: {drone.get("receiver_channels", "unavailable")} | transport ACK age: {drone.get("last_transport_ack_age_s", "unavailable")} s | adapter {drone.get("last_operation", "")}: {drone.get("operation_accepted", "unknown")} {drone.get("operation_guidance", "")}')
        self.evidence_status.set(f'Native arming-disable reasons: {drone.get("controller_arming_disable_reasons", "unavailable")} (flags: {drone.get("controller_arming_disable_flags", "unavailable")}). Recovery: {drone.get("recovery_policy", "unavailable")}. ARM and ANGLE require FC confirmation. Autonomous commissioning: not applicable.')
        self.tracking_status.set(f'Hand enabled: {self.manual_input.hand_enabled} | H toggles. Point screen-right/left to roll, up/down for forward/back pitch. Keyboard directions override hand. Tracking loss disables hand; H re-enables.')
        self.forward_status.set('Not applicable to manual flight')
        if visible and self.webcam_frame is not None and now-self.last_frame < .5:
            self.display(self.webcam, self.webcam_frame, 'webcam', (520, self.monitor_height()))

    def update_capture_quality(self, snapshot):
        dataset, quality = snapshot.get('dataset') or {}, snapshot.get('quality') or {}
        for side, name in enumerate(('left', 'right')):
            result = quality.get(name)
            if result:
                self.board_quality[side].set(f'{name.title()}: {"BOARD DETECTED" if result.get("found") else "BOARD MISSING"} | sharpness {result.get("sharpness", 0):.1f}\nExposure clipped {result.get("clipped_fraction", 0)*100:.1f}% | image coverage {result.get("coverage", 0)*100:.1f}%')
                self.board_quality_labels[side].configure(foreground='#176641' if result.get('found') and not result.get('reasons') else '#ae1900')
            else:
                self.board_quality[side].set(f'{name.title()}: target assessment unavailable — live preview does not require a checkerboard')
                self.board_quality_labels[side].configure(foreground='#686868')
        skew = self.number(quality.get('host_receipt_skew_s'))
        limit = dataset.get('settings', {}).get('pair_tolerance_s')
        self.pair_quality.set(f'Host receipt pairing: {skew*1000:.2f} ms / limit {limit*1000:.2f} ms — exposure synchronization unverified' if skew is not None and self.number(limit) is not None else 'Host receipt pairing unavailable; configure a dataset to assess stereo timing')
        accepted = quality.get('accepted') is True
        reasons = '; '.join(quality.get('reasons', []))
        self.capture_quality.set('Next capture: READY — accepted quality and pose diversity' if accepted else
                                 'Next capture: REJECTED — '+reasons if quality else 'Next capture: unavailable; select live stereo and configure a dataset')
        self.capture_quality_label.configure(foreground='#176641' if accepted else '#ae1900' if quality else '#686868')
        count = len(dataset.get('pairs', []))
        required = dataset.get('settings', {}).get('required_count', 20)
        self.capture_bar.configure(maximum=required, value=count)
        self.capture_progress.set(f'{count}/{required} accepted • {dataset.get("state", "no dataset")} • auto {"ON" if snapshot.get("auto_capture") else "OFF"}')

    def tick(self):
        if self.closed:
            return
        try:
            self._tick()
        except Exception as error:
            self.notice.set('Operator rendering: '+str(error)+'; onboard watchdogs remain independent')
        if not self.closed:
            self.tick_id = self.root.after(50, self.tick)

    def _tick(self):
        now = time.monotonic()
        try:
            frame = self.frames.get_nowait()
            self.webcam_frame = frame
            self.last_frame = now
        except queue.Empty:
            pass
        try:
            sample = self.output.get_nowait()
            self.latest_sample = sample
            if len(sample) > 5:
                self.worker_status = sample[5]
                if self.worker_status.get('worker_error'):
                    self.notice.set(self.worker_status['worker_error']+'; '+self.worker_status['guidance'])
            self.connection.sample = sample if sample[1] is not None else None
            if self.mode.get() != 'manual_stabilized' and sample[1] is None and self.connection.enabled:
                self.connection.request('HOLD')
        except queue.Empty:
            pass
        if self.mode.get() == 'manual_stabilized':
            self.manual_input.hand_sample(self.latest_sample, now)
            if not self.connection.enabled:
                self.manual_input.neutral()
                self.manual_input.throttle = 0.
            pilot = self.manual_input.update(now)
            self.connection.manual_sample = (now, pilot)
            self.manual_status.set(f'Pilot R/P/Y: {pilot[0]:+.2f} / {pilot[1]:+.2f} / {pilot[2]:+.2f} | throttle {pilot[3]:.1%} | hand {self.manual_input.hand_enabled}. Neutral levels attitude; throttle controls takeoff and landing.')
        if now-self.last_frame > .5:
            self.webcam.configure(image='', text='Webcam unavailable / stale; pointing is inhibited')
        for _ in range(16):
            try:
                reply = self.maintenance.events.get_nowait()
            except queue.Empty:
                break
            if 'local' in reply:
                self.notice.set(reply['local'])
            elif 'error' in reply:
                self.callbacks.pop(reply.get('id'), None)
                self.active_monitor_selection = None
                self.notice.set(reply['error'])
                if reply.get('id') == getattr(self, 'capture_request', None):
                    self.last_capture.set('Capture rejected — '+reply['error'])
            else:
                callback = self.callbacks.pop(reply.get('id'), None)
                if callback:
                    callback(reply['result'])
        if self.maintenance.state == 'failed' and self.maintenance.error != getattr(self, 'last_maintenance_error', None):
            self.last_maintenance_error = self.maintenance.error
            self.notice.set(self.maintenance.error)
            self.callbacks.clear()
            self.active_monitor_selection = None
            if getattr(self, 'capture_request', None):
                self.last_capture.set('Capture completion unavailable after maintenance disconnect; reconnect and inspect the persisted dataset before retrying')
        connected = now-self.connection.last_reply < .5
        status = self.connection.status if connected else {}
        drone = status.get('status', {})
        generated = self.number(self.maintenance.snapshot.get('remote_unix'))
        # Calibrate host clock offset at the sole hello; keep both receipt and
        # generation-age checks so delayed packets cannot revive stale displays.
        fresh = (now-self.maintenance.received < 1 and generated is not None and
                 -.1 <= time.time()-generated-self.maintenance.clock_offset < 1)
        snapshot = self.maintenance.snapshot if fresh else {}
        if connected and self.connection.started and self.operation_started is None:
            self.operation_started = now
        self.emergency_observed |= bool(self.connection.recovery_latched or status.get('latched') or drone.get('emergency'))
        if connected:
            if drone.get('blocked_reasons'):
                self.last_fault_report = str(drone['blocked_reasons'])
            elif drone.get('ready') is True:
                self.last_fault_report = ''
        inhibited = not drone['hardware_output_enabled'] if type(drone.get('hardware_output_enabled')) is bool else 'UNVERIFIED'
        fault = drone.get('blocked_reasons') if connected else 'Last observed fault (link stale): '+self.last_fault_report if self.last_fault_report else 'Current controller feedback required'
        power = self.observation(snapshot, 'flight/onboard_health')
        power_fault = ' | ONBOARD POWER/THERMAL FAULT' if power.get('healthy') is False else ''
        self.critical.set(f'Flight UDP: {"current" if connected else "DISCONNECTED / STALE"} | authorized: {self.connection.enabled if connected else "UNAVAILABLE"} | observed armed: {drone.get("armed", "UNAVAILABLE")} | mode: {drone.get("mode", "UNAVAILABLE")} | emergency latch: {self.emergency_observed} (observed this session)\nInhibition: {inhibited} | readiness: {drone.get("ready", "UNAVAILABLE")} | localization: {drone.get("localization_valid", "UNAVAILABLE")} | sensors: {drone.get("sensors_available", "UNAVAILABLE")} | {fault}{power_fault}')
        if self.mode.get() == 'manual_stabilized':
            self.critical.set(f'Manual stabilized | UDP {"current" if connected else "offline"} | authorized {self.connection.enabled if connected else False} | FC {drone.get("connected", "unknown")} | armed {drone.get("armed", "unknown")} | ANGLE {drone.get("angle_mode", "unknown")} | ready {drone.get("ready", False)}\n{fault or drone.get("detail", "Connect flight telemetry")}{power_fault}')
        title = self.tabs.tab(self.tabs.select(), 'text')
        if now-self.last_dashboard_update >= .1:
            self.update_dashboard(now, connected, status, drone, snapshot, title == 'Flight dashboard')
            self.last_dashboard_update = now
        if title == 'Stereo calibration':
            self.update_capture_quality(snapshot)
            if not self.inspecting_pair:
                self.display_images(self.stereo, self.ordered_images(snapshot), 'live', (460, max(120, min(230, self.root.winfo_height()-570))))
            dataset = snapshot.get('dataset') or {}
            ids = [pair['id'] for pair in dataset.get('pairs', [])]
            if ids != self.pair_ids:
                self.pairs.delete(0, 'end')
                for i, pair in enumerate(ids):
                    self.pairs.insert('end', f'{i+1}: {pair[:12]}')
                self.pair_ids = ids
            self.show(self.calibration_status, {'state': dataset.get('state', 'No dataset'), 'accepted': len(ids),
                'required': dataset.get('settings', {}).get('required_count'), 'quality': snapshot.get('quality'),
                'solve': snapshot.get('solve'), 'calibration': dataset.get('calibration'),
                'maintenance': self.maintenance.error if not fresh else 'Current; host receipt timestamps are not exposure synchronization'})
        elif title == 'Diagnostics':
            ground = self.observation(snapshot, 'diagnostics/ground') or self.observation(snapshot, 'perception/ground')
            if ground:
                self.ground_summary.set(f'Stereo ground: {ground["vertical_distance_m"]:.3f} m from body origin | variance {ground["variance_m2"]:.5f} m² | support {ground["inlier_fraction"]:.0%} | {ground["detail"]}')
            else:
                entry = snapshot.get('observations', {}).get('diagnostics/ground') or snapshot.get('observations', {}).get('perception/ground', {})
                self.ground_summary.set('Stereo ground unavailable / stale: '+entry.get('reason', 'Inspect depth, ground visibility, IMU and mounting; aircraft height is not ground distance'))
            self.display_images(self.diagnostic_images, self.ordered_images(snapshot), snapshot.get('view', 'none'))
            if self.last_diagnostic_received != (self.maintenance.received, fresh):
                self.draw_spatial(snapshot.get('observations', {}), generated_at=snapshot.get('remote_unix'))
                self.last_diagnostic_received = self.maintenance.received, fresh
            self.show(self.diagnostic_text, {'latest_reference_measurement': self.depth_result,
                'mount_reference': getattr(self, 'reference_result', None),
                'resources': snapshot.get('resources', 'Unavailable/stale'),
                'production': snapshot.get('observations', {'status': 'Unavailable/stale; connect maintenance'})})
        if self.connection.quitting and connected and status.get('safe_to_quit'):
            self.close()

    def draw_spatial(self, observations, canvas=None, generated_at=None):
        canvas = self.spatial_canvas if canvas is None else canvas
        canvas.delete('all')
        data = {'observations': observations, 'remote_unix': generated_at,
                '_clock_offset_s': self.maintenance.clock_offset}
        rejected_frames = []
        def in_map(topic):
            value = self.observation(data, topic)
            frame = value.get('frame', value.get('header', {}).get('frame_id'))
            if value and frame != 'map':
                rejected_frames.append(str(frame))
                return {}
            return value
        cloud, occupancy = in_map('perception/occupied_points') or in_map('diagnostics/occupied_points'), in_map('mapping/occupied_voxels')
        state, trajectory = in_map('perception/state_estimate') or in_map('diagnostics/state_estimate'), in_map('planning/trajectory')
        position = self.vector(state.get('position')) if state.get('valid') is True else None
        origin = position[:2] if position is not None else [0, 0]
        width, height = max(1, canvas.winfo_width()), max(1, canvas.winfo_height())
        if width < 10:
            width, height = int(canvas.cget('width')), int(canvas.cget('height'))
        scale = 25
        def project(x, y):
            return width/2 + (x-origin[0])*scale, (height+30)/2-(y-origin[1])*scale
        for distance in range(-10, 11, 2):
            x, y = project(origin[0]+distance, origin[1])
            canvas.create_line(x, 35, x, height, fill='#293d50', tags='grid')
            x, y = project(origin[0], origin[1]+distance)
            canvas.create_line(0, y, width, y, fill='#293d50', tags='grid')
        for point in cloud.get('points', [])[:2000]:
            if self.vector(point) is not None:
                x, y, _ = point
                px, py = project(x, y)
                canvas.create_rectangle(px-1, py-1, px+1, py+1, fill='#efb260', outline='', tags='observed')
        for point in occupancy.get('points', [])[:2000]:
            if self.vector(point) is not None:
                px, py = project(point[0], point[1])
                canvas.create_rectangle(px-2, py-2, px+2, py+2, outline='#da788b', tags='occupied')
        points2 = [self.vector(p.get('position')) for p in trajectory.get('points', [])[:2000]]
        points2 = [p for p in points2 if p is not None]
        if len(points2) >= 2:
            canvas.create_line(*[coordinate for x, y, _ in points2 for coordinate in project(x, y)], fill='#62d9fa', width=2, tags='trajectory')
        if position is not None:
            px, py = project(*origin)
            canvas.create_oval(px-5, py-5, px+5, py+5, fill='#a3f3a3', tags='pose')
        caption = 'Map XY • 2 m grid • green estimated pose; blue planned artifact; amber observed points; pink occupancy.'
        if position is None:
            caption += ' Pose unavailable.'
        if rejected_frames:
            caption += ' Hidden incompatible frames: '+', '.join(rejected_frames)
        canvas.create_text(8, 6, anchor='nw', fill='white', width=max(1, width-16), text=caption, tags='legend')

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.root.after_cancel(self.tick_id)
        self.maintenance.close()
        if self.worker:
            self.worker.terminate()
            self.worker.join(timeout=1)
        if hasattr(self.connection, 'close'):
            self.connection.close()
        self.callbacks.clear()
        self.photos.clear()
        self.webcam_frame = None
        self.root.destroy()

    def run(self):
        self.root.mainloop()
