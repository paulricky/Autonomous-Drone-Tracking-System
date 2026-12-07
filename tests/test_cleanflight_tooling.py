"""Fictitious hardware fixtures stay explicit and cannot become real evidence."""
import json
from pathlib import Path
import struct

import numpy as np
import pytest

from robotics_tools.simulation.cleanflight_mock import MockPlant, simulated_profile, write_simulated_setup


def test_profile_golden_fixture_and_explicit_simulation(tmp_path):
    fixture = Path(__file__).parents[1]/'src/robotics_core/test/cleanflight_simulated_profile.json'
    assert json.loads(fixture.read_text()) == simulated_profile()
    config, profile, key = write_simulated_setup(tmp_path)
    assert config.is_file() and profile.is_file() and key.stat().st_mode & 0o077 == 0
    assert json.loads(profile.read_text())['simulated'] is True
    with pytest.raises(FileExistsError):
        write_simulated_setup(tmp_path)


def test_mock_full_eight_channel_frames_and_json_status_after_priming():
    plant = MockPlant(simulated_profile())
    assert not plant.command(bytes(8), 1.)
    assert not plant.command(struct.pack('<8H', *([2500]*8)), 1.)
    neutral = plant.profile['control']['neutral']
    assert plant.command(struct.pack('<8H', *neutral), 1.)
    # NumPy booleans must not crash status serialization when the first RC arrives.
    assert json.loads(json.dumps(dict(armed=plant.armed))) == {'armed': False}
    assert not plant.armed and plant.rc_frames == 1


def test_angle_and_specific_thrust_fixture_has_coupled_dynamics():
    plant = MockPlant(simulated_profile())
    channels = plant.profile['control']['neutral'].copy()
    channels[4], channels[1], channels[3] = 2000, 1540, 1400
    assert plant.command(struct.pack('<8H', *channels), 0.)
    for i in range(20):
        plant.command(struct.pack('<8H', *channels), i*.01)
        plant.step(.01, i*.01)
    assert plant.rpy[1] > 0 and plant.position[0] > 0
    assert np.isfinite(plant.specific_force).all()
    assert plant.unsafe_disarms == 0
