import binascii
import http.client
import json
import os
from pathlib import Path
import struct
import tempfile
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest

from lidar_tuning.battery import BatteryTelemetry, read_idle_voltage
from lidar_tuning.server import Console, make_server


def test_full_reference_and_stale_telemetry():
    now=[10.];battery=BatteryTelemetry(lambda:now[0])
    assert battery.state()['estimated_percent'] is None
    battery.update(12.7)
    assert battery.state()['estimated_percent']==100
    now[0]+=2.1
    assert not battery.state()['fresh'] and battery.state()['estimated_percent'] is None
    assert battery.state()['voltage_v']==12.7


def test_idle_read_expires_without_claiming_current_charge():
    now=[0.];battery=BatteryTelemetry(lambda:now[0]);battery.update(11.6,'idle_read')
    assert battery.state()['estimated_percent']==50
    now[0]=31
    assert battery.state()['estimated_percent'] is None


@pytest.mark.parametrize('value',[float('nan'),float('inf'),0.,-1.,True])
def test_invalid_measurements_do_not_become_full_battery(value):
    b=BatteryTelemetry();b.update(value)
    assert not b.state()['fresh']


def test_voltage_outside_3s_range_has_no_percent():
    b=BatteryTelemetry();b.update(16.8)
    assert b.state()['voltage_v']==16.8 and b.state()['estimated_percent'] is None


def context(running=False,busy=False,pending=None):
    b=BatteryTelemetry()
    backend=NS(demo=False,battery=b,battery_state=b.state,targets=lambda:[])
    runtime=NS(lock=threading.RLock(),pending=pending,_running=lambda:running,_hardware_busy=lambda:busy)
    return Console(backend,'/tmp/unused_battery_test_profiles',runtime)


@pytest.mark.parametrize('running,busy,pending',[(True,False,None),(False,True,None),(False,False,'starting')])
def test_serial_port_not_opened_during_vehicle_use(running,busy,pending):
    c=context(running,busy,pending)
    with patch('lidar_tuning.server.read_idle_voltage') as read:
        with pytest.raises(ValueError):c.read_battery()
        read.assert_not_called()


def test_read_uses_live_topic_without_serial_if_available():
    c=context(True,True);c.backend.battery.update(12.4)
    with patch('lidar_tuning.server.read_idle_voltage') as read:
        assert c.read_battery()['voltage_v']==12.4
        read.assert_not_called()


def test_idle_api_reads_without_starting_a_controller():
    c=context()
    with patch('lidar_tuning.server.read_idle_voltage',return_value=12.7) as read:
        state=c.read_battery()
        assert state['estimated_percent']==100 and state['source']=='idle_read'
        read.assert_called_once_with()


def test_wire_request_contains_only_get_values():
    import pty
    master,slave=pty.openpty();slave_name=os.ttyname(slave);requests=[]
    def respond():
        requests.append(os.read(master,100))
        raw=bytearray(29);raw[0]=4;struct.pack_into('>h',raw,27,127)
        frame=bytes([2,len(raw)])+raw+binascii.crc_hqx(raw,0).to_bytes(2,'big')+bytes([3])
        os.write(master,frame)
    worker=threading.Thread(target=respond,daemon=True);worker.start()
    try:
        assert read_idle_voltage(slave_name,timeout=1.)==12.7
        worker.join(timeout=1)
        assert requests==[bytes([2,1,4])+binascii.crc_hqx(bytes([4]),0).to_bytes(2,'big')+bytes([3])]
    finally:
        os.close(master);os.close(slave)


def test_battery_endpoint_works_without_controller_target():
    c=context();c.backend.battery.update(12.7)
    server=make_server(c,0);worker=threading.Thread(target=server.serve_forever,daemon=True);worker.start()
    try:
        conn=http.client.HTTPConnection('127.0.0.1',server.server_port)
        conn.request('GET','/api/battery');response=conn.getresponse();data=json.loads(response.read())
        assert response.status==200 and data['estimated_percent']==100
        conn.close()
    finally:
        server.shutdown();worker.join(timeout=2);server.server_close()
