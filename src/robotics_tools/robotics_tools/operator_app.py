"""Unified Intel Mac operator window using existing UDP control and SSH maintenance."""
from __future__ import annotations

import base64
import json
from pathlib import Path
import queue
import shlex
import subprocess
import threading
import time

import cv2
import numpy as np

from robotics_tools.perception.calibration_session import CaptureSettings
from robotics_tools.operations import EVIDENCE_FIELDS, EVIDENCE_KINDS, MODES


class RemoteMaintenance:
    """One SSH process and bounded latest snapshot; never forwards flight commands."""
    def __init__(self):
        self.process = None
        self.snapshot = {}
        self.received = 0
        self.events = queue.Queue(32)
        self.pending = queue.Queue(16)
        self.error = 'Maintenance disconnected'
        self.sequence = 0
        self.generation = 0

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
        generation = self.generation
        def receive():
            try:
                for line in process.stdout:
                    if generation != self.generation:
                        return
                    if len(line) > 16 * 1024 * 1024:
                        raise ValueError('Remote diagnostic packet exceeded limit')
                    packet = json.loads(line)
                    self.snapshot = packet.get('snapshot', {})
                    self.received = time.monotonic()
                    for reply in packet.get('replies', []):
                        self.events.put(reply, timeout=1)
                    if packet.get('error'):
                        self.error = packet['error']
                if generation == self.generation:
                    self.error = 'Maintenance disconnected; reconnect to the running container. Native watchdogs remain independent.'
            except Exception as error:
                if generation == self.generation:
                    self.error = str(error)
        def send():
            try:
                while process.poll() is None and generation == self.generation:
                    try:
                        request = self.pending.get(timeout=.2)
                    except queue.Empty:
                        continue
                    process.stdin.write(json.dumps(request, allow_nan=False) + '\n')
                    process.stdin.flush()
            except (BrokenPipeError, OSError) as error:
                if generation == self.generation:
                    self.error = str(error)
        def errors():
            for line in process.stderr:
                if generation == self.generation:
                    self.error = line.strip()[-1000:]
        for action in (receive, send, errors):
            threading.Thread(target=action, daemon=True).start()
        self.request('hello')

    def request(self, command, **values):
        if self.process is None or self.process.poll() is not None:
            raise ValueError('Connect maintenance to a running onboard container first')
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
        self.pending = queue.Queue(16)
        self.events = queue.Queue(32)
        self.snapshot = {}
        self.received = 0


class OperatorApplication:
    def __init__(self, args, connection, context, worker_target):
        import tkinter as tk
        from tkinter import ttk
        self.tk, self.ttk = tk, ttk
        self.root = tk.Tk()
        self.root.title('Drone operator — output requires native commissioning and authorization')
        self.root.geometry('1240x900')
        self.args, self.connection = args, connection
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
        self.worker_status = {}
        self.pair_ids = []
        self.last_dataset_signature = None
        self.inspecting_pair = False
        self.depth_result = None
        self.last_diagnostic_received = None
        self.critical = tk.StringVar(value='Disconnected. Arming state, actuator inhibition and localization are UNAVAILABLE.')
        self.notice = tk.StringVar(value='Startup never arms. Use Connection to initialize maintenance; flight authorization uses S separately.')
        ttk.Label(self.root, textvariable=self.critical, foreground='#ae1900', wraplength=1210, font=('', 12, 'bold')).pack(fill='x', padx=8, pady=6)
        controls = ttk.Frame(self.root)
        controls.pack(fill='x', padx=8)
        for label, command in [('S Session', 'ENABLE'), ('A Arm', 'ARM'), ('T Takeoff', 'TAKEOFF'), ('Space Hold', 'HOLD'), ('L Land', 'LAND'), ('E Emergency latch', 'EMERGENCY'), ('D Grounded disarm', 'DISARM'), ('Q Safe quit', 'QUIT')]:
            ttk.Button(controls, text=label, command=lambda c=command: self.flight(c)).pack(side='left', padx=2)
        ttk.Label(self.root, textvariable=self.notice, wraplength=1210).pack(fill='x', padx=8, pady=5)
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
        self.tabs.bind('<<NotebookTabChanged>>', self.tab_changed)
        self.root.after(50, self.tick)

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
        widget.delete('1.0', 'end')
        widget.insert('end', rendered)
        self.displayed_text[str(widget)] = rendered

    def call(self, command, callback=None, **values):
        try:
            request = self.maintenance.request(command, **values)
            if callback:
                self.callbacks[request] = callback
        except (ValueError, queue.Full) as error:
            self.notice.set(str(error))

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
        self.ttk.Button(actions, text='Start acquisition-only preview', command=lambda: self.preview_lifecycle(True)).pack(side='left')
        self.ttk.Button(actions, text='Stop acquisition-only preview', command=lambda: self.preview_lifecycle(False)).pack(side='left')
        self.ttk.Button(actions, text='Start calibrated diagnostics', command=lambda: self.preview_lifecycle('perception')).pack(side='left')
        self.connection_text = self.text(page)
        self.show(self.connection_text, '1. Verify SSH key access and trusted host identity.\n2. Enter measured persistent camera identities in Stereo calibration.\n3. Start acquisition-only preview, then connect maintenance.\n4. For production diagnostics select the existing production container instead. No second camera owner is started.\n5. Start the webcam independently from the Flight dashboard. A missing pointing reference never prevents calibration or diagnostics.\n6. Operator session, arm and takeoff remain separate authorized requests.\n\nSource/image/container revision: use Pi deployment status; maintenance hello reports configuration revision.\nSensing restriction: forward stereo provides no surrounding turning/braking-volume guarantee.')

    def connect(self):
        try:
            self.maintenance.connect(self.ssh.get(), self.container.get(), self.config_target.get())
            self.callbacks.clear()
            self.call('hello', lambda result: self.show(self.connection_text, result))
            self.notice.set('Connecting authenticated SSH maintenance; no flight session enabled')
        except (ValueError, OSError) as error:
            self.notice.set(str(error))

    def preview_lifecycle(self, start):
        try:
            settings = self.capture_settings() if start is True else None
            destination = self.ssh.get()
            if not destination or destination.startswith('-') or any(c.isspace() for c in destination):
                raise ValueError('Enter SSH user@Pi-host')
            repository = self.repository.get()
            if repository.startswith('~/'):
                repository = '${HOME}/' + shlex.quote(repository[2:])
            else:
                repository = shlex.quote(repository)
            args = ['bash', 'scripts/pi_deploy.sh', 'perception'] if start == 'perception' else ['bash', 'scripts/pi_deploy.sh', 'preview', str(settings.width), str(settings.height), str(settings.fps), settings.pixel_format] if start else ['bash', 'scripts/pi_deploy.sh', 'preview-stop']
            identities = ['LEFT_CAMERA_DEVICE='+self.capture_values['left_camera_id'].get(), 'RIGHT_CAMERA_DEVICE='+self.capture_values['right_camera_id'].get()] if start else []
            command = 'cd ' + repository + ' && ' + shlex.join(['env', *identities, *args])
            self.notice.set('Starting acquisition-only preview…' if start else 'Stopping acquisition-only preview…')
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
        self.webcam = self.ttk.Label(page, text='Webcam stopped. Diagnostics/calibration are available without a pointing reference.')
        self.webcam.pack()
        actions = self.ttk.Frame(page)
        actions.pack(fill='x')
        self.ttk.Button(actions, text='Start webcam / hand tracking', command=self.start_webcam).pack(side='left')
        for axis in range(3):
            self.ttk.Button(actions, text='Capture reference +'+ 'XYZ'[axis], command=lambda a=axis: self.worker_command({'command': 'axis', 'axis': a})).pack(side='left')
        self.ttk.Button(actions, text='Save measured pointing reference', command=self.save_reference).pack(side='left')
        ref = self.ttk.Frame(page)
        ref.pack(fill='x')
        self.reference_frame = self.entry(ref, 0, 'Commissioned map reference ID', '')
        self.reference_error = self.entry(ref, 1, 'Measured alignment uncertainty (degrees)', '')
        self.ttk.Label(page, text='For each reference, point along independently measured map +X/+Y/+Z and keep the hand steady. Reference expires after 30 minutes.').pack(anchor='w')
        self.dashboard = self.text(page, height=11)

    def start_webcam(self):
        if self.worker and self.worker.is_alive():
            return
        self.worker = self.context.Process(target=self.worker_target,
            args=(self.frames, self.output, self.args.calibration, self.args.camera, self.worker_commands), daemon=True)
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
        form = self.ttk.Frame(page)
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
        self.ttk.Label(page, text='Columns/rows are INNER CORNERS, not printed squares. Measure several actual printed squares with a ruler, divide by their count, convert mm ÷ 1000 to metres. Camera names shown are historical; verify ordering.').pack(fill='x')
        naming = self.ttk.Frame(page)
        naming.pack(fill='x')
        self.dataset_name = self.entry(naming, 0, 'Persistent dataset name (resume uses recorded settings)', 'checkerboard')
        actions = self.ttk.Frame(page)
        actions.pack(fill='x', pady=3)
        for index, (label, action) in enumerate([('Create dataset', self.create_dataset), ('Resume dataset', self.resume_dataset), ('Import CLI dataset', self.import_dataset), ('Live stereo', self.live_stereo),
                              ('Persist camera settings', self.persist_camera_settings),
                              ('Resume capture', lambda: self.call('resume')), ('Capture pair', lambda: self.call('capture')),
                              ('Auto capture', lambda: self.call('auto', enabled=True)), ('Pause', lambda: self.call('pause')),
                              ('Cancel / preserve', lambda: self.call('cancel')), ('Run calibration', lambda: self.call('calibrate')),
                              ('Persist selected calibration', lambda: self.call('activate'))]):
            self.ttk.Button(actions, text=label, command=action).grid(row=index//6, column=index%6, sticky='ew', padx=1)
        previews = self.ttk.Frame(page)
        previews.pack(fill='x')
        self.stereo = [self.ttk.Label(previews, text=side+' preview unavailable') for side in ('Left', 'Right')]
        for label in self.stereo:
            label.pack(side='left', expand=True)
        bottom = self.ttk.Frame(page)
        bottom.pack(fill='both', expand=True)
        pairs = self.ttk.Frame(bottom)
        pairs.pack(side='left', fill='y')
        self.pairs = self.tk.Listbox(pairs, height=5, width=25)
        self.pairs.pack(fill='y', expand=True)
        self.ttk.Button(pairs, text='Inspect selected pair', command=self.inspect_pair).pack()
        self.ttk.Button(pairs, text='Delete / replace selected', command=self.delete_pair).pack()
        self.calibration_status = self.text(bottom, height=6)

    def capture_settings(self):
        integers = ('columns', 'rows', 'width', 'height', 'required_count')
        strings = ('left_camera_id', 'right_camera_id', 'pixel_format')
        return CaptureSettings(**{name: int(var.get()) if name in integers else var.get() if name in strings else float(var.get()) for name, var in self.capture_values.items()})

    def create_dataset(self):
        from dataclasses import asdict
        try:
            self.call('dataset', settings=asdict(self.capture_settings()), name=self.dataset_name.get())
            self.call('view', view='raw')
        except ValueError as error:
            self.notice.set(str(error))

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
            self.ttk.Button(actions, text=view.title(), command=lambda v=view: self.call('view', view=v)).pack(side='left')
        self.ttk.Label(page, text='Read-only production outputs. Only selected image/cloud products subscribe; stale measurements disappear. Cloud view is map XY; forward coverage remains limited.').pack(fill='x')
        previews = self.ttk.Frame(page)
        previews.pack(fill='x')
        self.diagnostic_images = [self.ttk.Label(previews, text='No current diagnostic image') for _ in range(2)]
        for label in self.diagnostic_images:
            label.pack(side='left', expand=True)
        self.spatial_canvas = self.tk.Canvas(page, width=900, height=260, background='#17222c', highlightthickness=0)
        self.spatial_canvas.pack(fill='x')
        self.diagnostic_images[0].bind('<Button-1>', self.depth_click)
        distance = self.ttk.Frame(page)
        distance.pack(fill='x')
        self.reference_distance = self.entry(distance, 0, 'Independent reference target distance (m); select Depth and click target', '')
        self.diagnostic_text = self.text(page)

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
        self.ttk.Button(page, text='Evaluate current evidence', command=lambda: self.call('readiness', lambda result: self.show(self.readiness_text, result), mode=self.readiness_mode.get())).pack(anchor='w')
        self.ttk.Label(page, text='Advisory evidence readiness is separate from native real-time authorization. Missing/stale observations are UNVERIFIED; no record clears a safety latch.').pack(fill='x')
        self.readiness_text = self.text(page)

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
        self.connection.request(command)
        self.notice.set('Requested '+command+'; acknowledgement and observed controller state remain separate')

    def keyboard(self, event):
        if event.widget.winfo_class() in ('Entry', 'TEntry', 'Text', 'TCombobox', 'Listbox'):
            return
        command = {'s': 'ENABLE', 'a': 'ARM', 't': 'TAKEOFF', 'space': 'HOLD', 'l': 'LAND', 'e': 'EMERGENCY', 'd': 'DISARM', 'q': 'QUIT'}.get(event.keysym.lower())
        if command:
            self.flight(command)

    def tab_changed(self, _):
        title = self.tabs.tab(self.tabs.select(), 'text')
        if self.maintenance.process:
            self.call('view', view='raw' if title == 'Stereo calibration' else 'none')

    def display(self, widget, image, key):
        height, width = image.shape[:2]
        scale = min(560/width, 260/height, 1.)
        shown_width, shown_height = max(1, int(width*scale)), max(1, int(height*scale))
        image = cv2.resize(image, (shown_width, shown_height))
        ok, encoded = cv2.imencode('.png', image, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            return
        photo = self.tk.PhotoImage(master=self.root, data=base64.b64encode(encoded).decode('ascii'), format='PNG')
        self.photos[key] = photo
        widget.configure(image=photo, text='')
        return width, height, shown_width, shown_height

    def display_images(self, widgets, images, label):
        for index, widget in enumerate(widgets):
            if index < len(images):
                if self.displayed_images.get(str(widget)) == images[index]:
                    continue
                image = cv2.imdecode(np.frombuffer(base64.b64decode(images[index]), np.uint8), cv2.IMREAD_COLOR)
                if image is not None:
                    size = self.display(widget, image, str(id(widget)))
                    self.displayed_images[str(widget)] = images[index]
                    if label == 'depth' and index == 0:
                        self.photos['depth_original'] = size
            else:
                widget.configure(image='', text='Unavailable / stale')
                self.displayed_images.pop(str(widget), None)

    def tick(self):
        try:
            self._tick()
        except Exception as error:
            self.notice.set('Operator rendering: '+str(error)+'; onboard watchdogs remain independent')
        if self.root.winfo_exists():
            self.root.after(50, self.tick)

    def _tick(self):
        now = time.monotonic()
        try:
            frame = self.frames.get_nowait()
            self.display(self.webcam, frame, 'webcam')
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
            if sample[1] is None and self.connection.enabled:
                self.connection.request('HOLD')
        except queue.Empty:
            pass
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
                self.notice.set(reply['error'])
            else:
                callback = self.callbacks.pop(reply.get('id'), None)
                if callback:
                    callback(reply['result'])
                else:
                    self.notice.set('Maintenance result: '+json.dumps(reply['result'], default=str)[:350])
        connected = now-self.connection.last_reply < .5
        status = self.connection.status if connected else {}
        drone = status.get('status', {})
        inhibited = not drone['hardware_output_enabled'] if type(drone.get('hardware_output_enabled')) is bool else 'UNVERIFIED'
        self.critical.set(f'Flight UDP: {"current" if connected else "DISCONNECTED / STALE"} | authorized: {self.connection.enabled if connected else "UNAVAILABLE"} | observed armed: {drone.get("armed", "UNAVAILABLE")} | mode: {drone.get("mode", "UNAVAILABLE")} | emergency latch: {self.connection.recovery_latched or status.get("latched", False)}\nInhibition: {inhibited} | readiness: {drone.get("ready", "UNAVAILABLE")} | localization: {drone.get("localization_valid", "UNAVAILABLE")} | sensors: {drone.get("sensors_available", "UNAVAILABLE")} | {drone.get("blocked_reasons", "Current controller feedback required")}')
        title = self.tabs.tab(self.tabs.select(), 'text')
        if title == 'Flight dashboard':
            self.show(self.dashboard, {'classification': 'Authenticated status report; ACK is not physical execution',
                'telemetry_age_s': now-self.connection.last_reply if self.connection.last_reply else None,
                'controller': drone, 'navigation': status.get('navigation', 'unavailable'), 'last_acknowledgement': self.connection.last_ack,
                'pointing': self.latest_sample if self.latest_sample and now-self.latest_sample[0] < .2 else 'Unavailable/stale', 'worker_alive': bool(self.worker and self.worker.is_alive()),
                'reference_and_worker_status': self.worker_status,
                'restrictions': 'Forward sensing only; independent pilot recovery required. No verified physical flight timer is available.'})
        fresh = now-self.maintenance.received < 1
        snapshot = self.maintenance.snapshot if fresh else {}
        if title == 'Stereo calibration':
            if not self.inspecting_pair:
                self.display_images(self.stereo, snapshot.get('images', []), 'live')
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
            self.display_images(self.diagnostic_images, snapshot.get('images', []), snapshot.get('view', 'none'))
            if self.last_diagnostic_received != (self.maintenance.received, fresh):
                self.draw_spatial(snapshot.get('observations', {}))
                self.last_diagnostic_received = self.maintenance.received, fresh
            self.show(self.diagnostic_text, {'latest_reference_measurement': self.depth_result,
                'resources': snapshot.get('resources', 'Unavailable/stale'),
                'production': snapshot.get('observations', {'status': 'Unavailable/stale; connect maintenance'})})
        if self.connection.quitting and connected and status.get('safe_to_quit'):
            self.close()

    def draw_spatial(self, observations):
        canvas = self.spatial_canvas
        canvas.delete('all')
        cloud = observations.get('perception/occupied_points', {}).get('value') or {}
        occupancy = observations.get('mapping/occupied_voxels', {}).get('value') or {}
        points = np.asarray(cloud.get('points', []), dtype=float)
        state = observations.get('perception/state_estimate', {}).get('value') or {}
        trajectory = observations.get('planning/trajectory', {}).get('value') or {}
        poses = [p.get('position', {}) for p in trajectory.get('points', [])]
        points2 = [tuple(p.get(k, 0) for k in ('x', 'y')) for p in poses]
        position = state.get('position') if state.get('valid') else None
        origin = [position.get('x', 0), position.get('y', 0)] if position else [0, 0]
        width = max(600, canvas.winfo_width())
        scale = 25
        def project(x, y):
            return width/2 + (x-origin[0])*scale, 135-(y-origin[1])*scale
        for distance in range(-10, 11, 2):
            x, y = project(origin[0]+distance, origin[1])
            canvas.create_line(x, 20, x, 250, fill='#293d50')
            x, y = project(origin[0], origin[1]+distance)
            canvas.create_line(0, y, width, y, fill='#293d50')
        if points.ndim == 2 and points.shape[1] == 3:
            for x, y, _ in points[:2000]:
                px, py = project(x, y)
                canvas.create_rectangle(px-1, py-1, px+1, py+1, fill='#efb260', outline='')
        for point in occupancy.get('points', [])[:2000]:
            if len(point) == 3:
                px, py = project(point[0], point[1])
                canvas.create_rectangle(px-2, py-2, px+2, py+2, outline='#da788b')
        if len(points2) >= 2:
            canvas.create_line(*[coordinate for x, y in points2[:2000] for coordinate in project(x, y)], fill='#62d9fa', width=2)
        if position:
            px, py = project(*origin)
            canvas.create_oval(px-5, py-5, px+5, py+5, fill='#a3f3a3')
        canvas.create_text(8, 8, anchor='nw', fill='white', text=f'Map XY metres | grid 2 m | cloud: {cloud.get("frame", "UNAVAILABLE")} | green pose; blue plan; amber points; pink occupied voxels. No unseen-space guarantee.')

    def close(self):
        self.maintenance.close()
        if self.worker:
            self.worker.terminate()
            self.worker.join(timeout=1)
        if hasattr(self.connection, 'close'):
            self.connection.close()
        self.root.destroy()

    def run(self):
        self.root.mainloop()
