"""Read-only 3S battery display; voltage index, not a calibrated fuel gauge."""
import math
import threading
import time

FULL_REFERENCE_V = 12.7  # User confirmed full charge at this VESC reading.
LOW_DISPLAY_V = 10.5    # Display range endpoint, NOT a motor cutoff setting.


class BatteryTelemetry:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.voltage = None
        self.timestamp = None
        self.source = None

    def update(self, voltage, source='ros'):
        if isinstance(voltage, bool) or not isinstance(voltage, (float, int)) or not math.isfinite(voltage) or not 0 < voltage < 100:
            return
        with self.lock:
            self.voltage, self.timestamp, self.source = float(voltage), self.clock(), source

    def state(self):
        with self.lock:
            age = None if self.timestamp is None else max(0., self.clock()-self.timestamp)
            fresh = age is not None and age <= (30. if self.source == 'idle_read' else 2.)
            plausible = self.voltage is not None and 8. <= self.voltage <= 13.2
            percent = None
            if fresh and plausible:
                percent = round(max(0., min(100., 100.*(self.voltage-LOW_DISPLAY_V)/(FULL_REFERENCE_V-LOW_DISPLAY_V))))
            return dict(voltage_v=self.voltage, estimated_percent=percent, fresh=fresh,
                        age_s=age, source=self.source, assumed_cells=3, capacity_mah=5250,
                        full_reference_v=FULL_REFERENCE_V, approximate=True,
                        voltage_in_3s_range=plausible,
                        model='linear_voltage_indicator', low_display_v=LOW_DISPLAY_V)


def read_idle_voltage(port='/dev/sensors/vesc', timeout=.8):
    """Only COMM_GET_VALUES (4). Caller must serialize with vehicle start/stop."""
    import os, termios, tty, fcntl, select, binascii, struct
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    saved = None
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        saved = termios.tcgetattr(fd)
        tty.setraw(fd, termios.TCSANOW)
        payload = bytes([4])
        request = bytes([2, 1])+payload+binascii.crc_hqx(payload, 0).to_bytes(2, 'big')+bytes([3])
        if os.write(fd, request) != len(request):
            raise ValueError('전압 읽기 요청을 보내지 못했습니다.')
        data = bytearray()
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            if select.select([fd], [], [], min(.1, max(0., deadline-time.monotonic())))[0]:
                data.extend(os.read(fd, 8192))
            while len(data) >= 2:
                if data[0] not in (2, 3):
                    del data[0]
                    continue
                header = data[0]
                if len(data) < header:
                    break
                size = int.from_bytes(data[1:header], 'big')
                if not 0 < size <= 1024:
                    del data[0]
                    continue
                total = header+size+3
                if len(data) < total:
                    break
                raw = bytes(data[header:header+size])
                valid = data[total-1] == 3 and int.from_bytes(data[header+size:header+size+2], 'big') == binascii.crc_hqx(raw, 0)
                del data[:total]
                if valid and len(raw) >= 29 and raw[0] == 4:
                    voltage = struct.unpack_from('>h', raw, 27)[0]/10.
                    if not 0 < voltage < 100:
                        raise ValueError('전압 응답이 유효하지 않습니다.')
                    return voltage
        raise ValueError('VESC 전압 응답이 없습니다. 배터리와 USB 연결을 확인해 주세요.')
    finally:
        try:
            if saved is not None:
                termios.tcsetattr(fd, termios.TCSANOW, saved)
        finally:
            os.close(fd)
