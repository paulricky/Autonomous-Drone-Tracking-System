"""Exercise actual subprocess I/O, initialization, shutdown and reconnection."""
import json
from pathlib import Path
import subprocess
import sys
import time

import pytest

from robotics_tools.operator_app import RemoteMaintenance


def wait_for(predicate):
    deadline = time.monotonic()+5
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.01)
    raise AssertionError('maintenance state transition timed out')


def test_one_hello_gates_requests_and_reconnect_reaps_the_old_subprocess(tmp_path, monkeypatch):
    script = tmp_path/'backend.py'
    log = tmp_path/'requests.jsonl'
    script.write_text('''import sys,json,time
for line in sys.stdin:
    request=json.loads(line)
    with open(sys.argv[1], 'a') as output: output.write(line)
    if request['command']=='hello': time.sleep(.15)
    print(json.dumps({'replies':[{'id':request['id'],'result':{'command':request['command']}}],
        'snapshot':{'remote_unix':time.time()-120}}), flush=True)
''')
    popen = subprocess.Popen
    processes = []
    def launch(args, **kwargs):
        assert args[:2] == ['ssh', '-T']
        process = popen([sys.executable, '-u', str(script), str(log)], **kwargs)
        processes.append(process)
        return process
    monkeypatch.setattr('robotics_tools.operator_app.subprocess.Popen', launch)
    remote = RemoteMaintenance()
    try:
        hello = remote.connect('operator@pi', 'robotics-preview')
        assert remote.state == 'connecting'
        with pytest.raises(ValueError, match='initialization'):
            remote.request('config')
        wait_for(lambda: remote.state == 'connected')
        assert remote.events.get(timeout=1)['id'] == hello
        assert remote.clock_offset == pytest.approx(120, abs=.2)
        with pytest.raises(ValueError, match='already initialized'):
            remote.request('hello')
        config = remote.request('config')
        wait_for(lambda: not remote.events.empty())
        assert remote.events.get(timeout=1)['id'] == config
        remote.connect('operator@pi', 'robotics-preview')
        assert processes[0].poll() == 0
        wait_for(lambda: remote.state == 'connected')
        requests = [json.loads(line)['command'] for line in log.read_text().splitlines()]
        assert requests == ['hello', 'config', 'hello']
    finally:
        remote.close()
    assert all(process.poll() == 0 for process in processes)
    assert remote.state == 'disconnected' and remote.received == 0
    assert not remote.snapshot and not remote.threads


def test_backend_ownership_failure_survives_eof_and_blocks_requests(tmp_path, monkeypatch):
    script = tmp_path/'conflict.py'
    script.write_text('import json\nprint(json.dumps({"error":"Another operator maintenance session owns this installation; owner PID 17"}), flush=True)\n')
    popen = subprocess.Popen
    monkeypatch.setattr('robotics_tools.operator_app.subprocess.Popen',
        lambda args, **kwargs: popen([sys.executable, '-u', str(script)], **kwargs))
    remote = RemoteMaintenance()
    try:
        remote.connect('operator@pi', 'robotics-preview')
        wait_for(lambda: remote.state == 'failed')
        assert 'owner PID 17' in remote.error
        with pytest.raises(ValueError, match='owner PID 17'):
            remote.request('config')
    finally:
        remote.close()
