import struct, threading, time, serial

class Rosmaster:
    HEAD = 0xFF
    DEVICE_ID = 0xFC
    FUNC_MOTOR = 0x10
    FUNC_MOTION = 0x12
    FUNC_REPORT_SPEED = 0x0A

    def __init__(self, car_type=1, com='/dev/myserial', delay=0.002, debug=False):
        self.car_type = car_type
        self.ser = serial.Serial(com, 115200, timeout=0.01)
        self.ser.flushInput()
        self.lock = threading.Lock()
        self.running = True
        self.odom_vx = 0.0
        self.odom_vy = 0.0
        self.odom_vz = 0.0
        self.voltage = 0.0

    def create_receive_threading(self):
        t = threading.Thread(target=self._recv, daemon=True)
        t.start()

    def _recv(self):
        buf = b''
        while self.running:
            try:
                with self.lock:
                    n = self.ser.in_waiting or 1
                    r = self.ser.read(n)
                if not r:
                    time.sleep(0.01)
                    continue
                buf += r
                while len(buf) >= 12:
                    if buf[0] != self.HEAD:
                        buf = buf[1:]
                        continue
                    total = buf[2] + 2
                    if len(buf) < total:
                        break
                    self._parse(buf[:total])
                    buf = buf[total:]
            except Exception:
                time.sleep(0.01)

    def _parse(self, f):
        if f[3] == self.FUNC_REPORT_SPEED and len(f) >= 12:
            self.odom_vx = struct.unpack('<h', f[4:6])[0] / 1000.0
            self.odom_vy = struct.unpack('<h', f[6:8])[0] / 1000.0
            self.odom_vz = struct.unpack('<h', f[8:10])[0] / 1000.0
            self.voltage = f[10] / 10.0

    def set_car_type(self, t):
        self.car_type = t

    def set_car_motion(self, vx, vy, vz):
        m1 = max(-100, min(100, int(-vx * 100)))
        m2 = max(-100, min(100, int(-vx * 100)))
        m3 = max(-100, min(100, int(vy * 100)))
        m4 = max(-100, min(100, int(vz * 100)))
        data = struct.pack('<bbbb', m1, m2, m3, m4)
        self._send(self.FUNC_MOTOR, data)

    def set_motion(self, vx, vy, vz):
        """FUNC_MOTION: Vx(mm/s), Vy(steer deg), Vz(angular rate). STM32 handles Ackermann kinematics."""
        parm = 0
        data = struct.pack('<Bhhh', parm, int(vx), int(vy), int(vz))
        self._send(self.FUNC_MOTION, data)

    def set_colorful_effect(self, *a, **kw):
        pass
    def set_beep(self, v):
        pass
    def get_version(self):
        return 0
    def get_battery_voltage(self):
        return self.voltage
    def get_accelerometer_data(self):
        return (0,0,0)
    def get_gyroscope_data(self):
        return (0,0,0)
    def get_magnetometer_data(self):
        return (0,0,0)
    def get_motion_data(self):
        return (self.odom_vx, self.odom_vy, self.odom_vz)

    def _send(self, cmd, data):
        dlen = len(data) + 3
        frame = bytes([self.HEAD, self.DEVICE_ID, dlen, cmd]) + data
        chk = sum(frame[2:]) & 0xFF
        frame += bytes([chk])
        with self.lock:
            self.ser.write(frame)
            self.ser.flush()

    def close(self):
        self.running = False
        self.set_car_motion(0, 0, 0)
        time.sleep(0.1)
        self.ser.close()
