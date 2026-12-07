"""Cross-language protocol test against the production C++ gateway, with no controller."""
import os
from pathlib import Path
import socket
import subprocess
import time
import uuid
import pytest
rclpy = pytest.importorskip('rclpy')
from std_msgs.msg import String, Empty
from robotics_tools.control.protocol import encode, decode
import json


@pytest.mark.parametrize('feedback_delay_s', [0., .25])
def test_native_gateway_single_t_and_emergency(tmp_path, feedback_delay_s):
    executable = os.environ.get('NATIVE_OPERATOR_EXECUTABLE')
    if not executable:
        pytest.skip('native gateway executable required')
    key = b'0123456789abcdef0123456789abcdef'
    key_file = tmp_path/'operator.key';key_file.write_bytes(key);key_file.chmod(0o600)
    reservation=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);reservation.bind(('127.0.0.1',0))
    port=reservation.getsockname()[1];reservation.close()
    namespace='/native_operator_test_'+uuid.uuid4().hex
    process=subprocess.Popen([executable,'--ros-args','-r','__ns:='+namespace,'-p','key_file:='+str(key_file),'-p','reference_frame_id:=measured','-p','bind_address:=127.0.0.1','-p','port:='+str(port)],stdout=subprocess.DEVNULL)
    rclpy.init();node=rclpy.create_node('native_operator_integration',namespace=namespace)
    state=dict(connected=True,ready=True,identity_verified=True,ground=True,armed=False,airborne=False,mode='POSCTL',takeoff_allowed=True,fixture_revision=0)
    publisher=node.create_publisher(String,'flight/status',10)
    commands=[];emergencies=[]
    sub=node.create_subscription(String,'flight/operator_request',lambda m:commands.append(m.data),10)
    emergency_sub=node.create_subscription(Empty,'flight/emergency_request',lambda m:emergencies.append(True),10)
    visible_state={}
    feedback_available_at=time.monotonic()+feedback_delay_s
    def publish_feedback():
        if time.monotonic() >= feedback_available_at:
            visible_state.update(state)
        publisher.publish(String(data=json.dumps(visible_state)))
    timer=node.create_timer(.03,publish_feedback)
    client=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);client.settimeout(.02)
    seq=0;session=None;last_response=None
    def spin(duration=.06):
        deadline=time.monotonic()+duration
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
    def send(command,wait=True,**extra):
        nonlocal seq,session,last_response
        seq+=1
        packet=encode(key,dict(time=time.time(),command=command,seq=seq,session=session,**extra))
        client.sendto(packet,('127.0.0.1',port))
        if not wait:return
        deadline=time.monotonic()+.4
        while time.monotonic()<deadline:
            spin(.01)
            try:response=decode(key,client.recv(8192))
            except socket.timeout:continue
            if command=='HELLO' or response.get('request_seq')==seq:
                if command=='HELLO':session=response['session']
                last_response=response
                return response
        raise AssertionError(f'no matching native acknowledgement: command={command}, last={last_response}, fixture={state}, published={visible_state}, process={process.poll()}')
    def await_condition(condition, description):
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            assert process.poll() is None, f'gateway exited while waiting for {description}'
            # Read-only authenticated heartbeats observe gateway state and keep
            # its real watchdog alive; ARM/TAKEOFF are never retried here.
            response=send('HEARTBEAT')
            if condition(response):
                return response
        raise AssertionError(f'{description}: last={last_response}, fixture={state}, published={visible_state}, commands={commands}, emergencies={emergencies}')
    def await_feedback():
        # A fixture mutation is not evidence the remote ROS subscription saw it.
        # The marker also prevents a previous revision satisfying a later wait.
        return await_condition(lambda response: all(
            response.get('status',{}).get(key)==value for key,value in state.items()),
            'gateway has not observed the current controller feedback revision')
    def change_feedback(**values):
        nonlocal feedback_available_at
        state.update(values)
        state['fixture_revision']+=1
        feedback_available_at=time.monotonic()+feedback_delay_s
    try:
        deadline=time.monotonic()+4
        while time.monotonic()<deadline:
            try:send('HELLO');break
            except AssertionError:pass
        assert session
        await_condition(lambda _: publisher.get_subscription_count()>0
                        and sub.get_publisher_count()>0 and emergency_sub.get_publisher_count()>0,
                        'ROS fixture endpoints not discovered')
        await_feedback()
        assert send('ENABLE')['enabled']
        assert 'REJECTED' in send('TAKEOFF')['result']
        arm=send('ARM')
        assert 'arm requested' in arm['result'], arm
        assert arm['status']['armed'] is False, arm
        await_condition(lambda _: commands==['ARM'], 'accepted ARM did not reach its ROS consumer')
        # An ARM acknowledgement alone never satisfies observed arming.
        assert 'REJECTED' in send('TAKEOFF')['result']
        change_feedback(armed=True)
        await_feedback()
        takeoff=send('TAKEOFF')
        assert 'takeoff requested' in takeoff['result'], takeoff
        assert 'REJECTED' in send('TAKEOFF')['result']
        assert 'REJECTED' in send('TAKEOFF')['result']
        await_condition(lambda _: commands.count('TAKEOFF')==1,
                        'accepted TAKEOFF did not reach its ROS consumer exactly once')
        assert commands.count('TAKEOFF')==1
        assert send('EMERGENCY')['latched']
        await_condition(lambda _: bool(emergencies), 'emergency did not reach its ROS consumer')
        assert emergencies
        assert send('ENABLE')['latched']
        assert 'REJECTED' in send('TAKEOFF')['result']
        change_feedback(armed=False)
        await_feedback()
        assert send('QUIT')['safe_to_quit']
    finally:
        client.close();process.terminate();process.wait(timeout=3)
        node.destroy_node();rclpy.shutdown()
