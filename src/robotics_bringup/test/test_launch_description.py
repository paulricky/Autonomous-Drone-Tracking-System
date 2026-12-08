"""Verify that the installed launch description can be constructed."""
import importlib.util
from pathlib import Path
import unittest

class LaunchDescriptionTest(unittest.TestCase):
    def test_physical_baseline_is_measured_not_hardcoded(self):
        path = Path(__file__).parents[1] / "launch" / "physical_flight.launch.py"
        spec = importlib.util.spec_from_file_location("physical_flight_baseline", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        measured = dict(expected_baseline_m=.0565, baseline_tolerance_m=.0005)
        module.validate_stereo_baseline(measured, measured.copy())
        for changes in (dict(expected_baseline_m=float("nan")),
                        dict(expected_baseline_m=True), dict(expected_baseline_m=0),
                        dict(baseline_tolerance_m=0), dict(baseline_tolerance_m=.03),
                        dict(baseline_tolerance_m=float("inf"))):
            with self.assertRaisesRegex(ValueError, "measured baseline"):
                module.validate_stereo_baseline({**measured, **changes}, measured)
        with self.assertRaisesRegex(ValueError, "same measured"):
            module.validate_stereo_baseline(measured, {**measured, "expected_baseline_m": .055})

    def test_perception_launches_construct(self):
        for name in ("synthetic_perception", "stereo_localization", "perception_navigation",
                     "uvc_stereo", "read_only_telemetry", "hardware_diagnostics",
                     "hardware_integration", "camera_calibration", "camera_preview", "manual_stabilized", "sensor_diagnostics", "mission_safety"):
            path = Path(__file__).parents[1] / "launch" / (name + ".launch.py")
            spec = importlib.util.spec_from_file_location(name, path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            self.assertTrue(module.generate_launch_description().entities)
    def test_diagnostics_launch_constructs(self):
        launch_file = Path(__file__).parents[1] / "launch" / "diagnostics.launch.py"
        spec = importlib.util.spec_from_file_location("diagnostics_launch", launch_file)
        module = importlib.util.module_from_spec(spec)
        self.assertIsNotNone(spec.loader)
        spec.loader.exec_module(module)
        description = module.generate_launch_description()
        self.assertEqual(len(description.entities), 5)


def test_manual_launch_needs_only_controller_and_key(tmp_path, monkeypatch):
    import yaml
    from launch import LaunchContext
    path = Path(__file__).parents[1]/'launch/manual_stabilized.launch.py'
    spec = importlib.util.spec_from_file_location('manual_launch_test', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    key = tmp_path/'operator.key'; key.write_bytes(b'x'*32); key.chmod(0o600)
    profile = tmp_path/'receiver.json'; profile.write_text('{}')
    config = tmp_path/'manual.yaml'
    config.write_text(yaml.safe_dump(dict(
        cleanflight_adapter=dict(ros__parameters=dict(serial_device='/dev/serial/by-id/test',
            simulation_mode=False, commissioning_file=str(profile))),
        operator_receiver=dict(ros__parameters=dict(key_file=str(key))))))
    context = LaunchContext(); context.launch_configurations['config'] = str(config)
    monkeypatch.setattr(module, 'validate_device', lambda path, root: path)
    monkeypatch.setattr(module, 'Node', lambda **values: values)
    monkeypatch.setattr(module, 'OnProcessExit', lambda **values: values)
    monkeypatch.setattr(module, 'RegisterEventHandler', lambda handler: handler)
    notifications = []
    monkeypatch.setattr(module, 'notify_supervisor', notifications.append)
    actions = module.start(context)
    nodes = actions[:3]
    assert [node['executable'] for node in nodes] == [
        'cleanflight_adapter_node', 'operator_receiver_node', 'onboard_health_node']
    assert all(node['package'] == 'robotics_core' for node in nodes)
    assert nodes[0]['parameters'][1]['operating_mode'] == 'manual_stabilized'
    assert nodes[0]['parameters'][1]['hardware_output_enabled'] is False
    assert notifications == [b'R']
    assert len(actions) == 6


def test_manual_initialization_exit_has_distinct_lifecycle_evidence(monkeypatch):
    from types import SimpleNamespace
    path = Path(__file__).parents[1]/'launch/manual_stabilized.launch.py'
    spec = importlib.util.spec_from_file_location('manual_lifecycle', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    events = []
    monkeypatch.setattr(module, 'notify_supervisor', events.append)
    assert len(module.component_exited(SimpleNamespace(returncode=2), SimpleNamespace(is_shutdown=False), 'cleanflight_adapter_node')) == 2
    assert events == [b'I']
    module.component_exited(SimpleNamespace(returncode=3), SimpleNamespace(is_shutdown=False), 'cleanflight_adapter_node')
    assert events[-1] == b'F'
    module.component_exited(SimpleNamespace(returncode=2), SimpleNamespace(is_shutdown=False), 'operator_receiver_node')
    assert events[-1] == b'F', 'another component exit must not claim the adapter never wrote outputs'
    module.component_exited(SimpleNamespace(returncode=0), SimpleNamespace(is_shutdown=True), 'cleanflight_adapter_node')
    assert len(events) == 3
