import socket
import struct
import threading
import time
import argparse

# CRC-16 CCITT (X25 CRC)
def x25_crc(data):
    crc = 0xFFFF
    for byte in data:
        tmp = byte ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
        crc &= 0xFFFF
    return crc

def pack_mavlink1(msg_id, payload, seq, sys_id=1, comp_id=1, crc_extra=0):
    payload_len = len(payload)
    header = struct.pack('<BBBBB', payload_len, seq, sys_id, comp_id, msg_id)
    msg_without_magic = header + payload
    crc_data = msg_without_magic + bytes([crc_extra])
    crc = x25_crc(crc_data)
    crc_l = crc & 0xFF
    crc_h = (crc >> 8) & 0xFF
    return b'\xFE' + msg_without_magic + bytes([crc_l, crc_h])

def pack_heartbeat(seq, custom_mode=0, type_=2, autopilot=12, base_mode=0, system_status=4, mavlink_version=3):
    # msgid=0, len=9, format='<IBBBBB', crc_extra=50
    payload = struct.pack('<IBBBBB', custom_mode, type_, autopilot, base_mode, system_status, mavlink_version)
    return pack_mavlink1(0, payload, seq, crc_extra=50)

def pack_sys_status(seq, voltage_battery, battery_remaining):
    # msgid=1, len=31, crc_extra=103
    payload = bytearray(31)
    struct.pack_into('<H', payload, 14, voltage_battery) # voltage_battery at offset 14 (millivolts)
    struct.pack_into('<b', payload, 20, battery_remaining) # battery_remaining at offset 20 (percent)
    return pack_mavlink1(1, bytes(payload), seq, crc_extra=103)

def pack_attitude_quaternion(seq, time_boot_ms, q1, q2, q3, q4, rollspeed, pitchspeed, yawspeed):
    # msgid=31, len=32, format='<Ifffffff', crc_extra=246
    payload = struct.pack('<Ifffffff', time_boot_ms, q1, q2, q3, q4, rollspeed, pitchspeed, yawspeed)
    return pack_mavlink1(31, payload, seq, crc_extra=246)

def pack_local_position_ned(seq, time_boot_ms, x, y, z, vx, vy, vz):
    # msgid=32, len=28, format='<Iffffff', crc_extra=185
    payload = struct.pack('<Iffffff', time_boot_ms, x, y, z, vx, vy, vz)
    return pack_mavlink1(32, payload, seq, crc_extra=185)

class MockFlightController:
    def __init__(self, bind_ip="127.0.0.1", bind_port=14557, send_port=14540):
        self.bind_ip = bind_ip
        self.bind_port = bind_port
        self.send_port = send_port
        self.sock = None
        self.running = False
        self.rx_thread = None
        self.tx_thread = None
        self.received_messages = []
        self.lock = threading.Lock()
        self.seq = 0
        self.stream_active = False

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        except Exception:
            pass
        self.sock.bind((self.bind_ip, self.bind_port))
        self.running = True
        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx_thread.start()

    def stop(self):
        self.running = False
        self.stream_active = False
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
        if self.rx_thread:
            self.rx_thread.join(timeout=1.0)

    def _rx_loop(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(2048)
                if not data:
                    continue
                with self.lock:
                    self.received_messages.append((time.time(), data))
                # Parse MAVLink 1 header if possible
                if len(data) >= 8 and data[0] == 0xFE:
                    payload_len = data[1]
                    seq = data[2]
                    sys_id = data[3]
                    comp_id = data[4]
                    msg_id = data[5]
                    payload = data[6:6+payload_len]
                    print(f"[Mock FC RX] Received MAVLink Msg: ID={msg_id}, len={payload_len}, seq={seq} from {addr}", flush=True)
                else:
                    print(f"[Mock FC RX] Received raw data: {data.hex()} from {addr}", flush=True)
            except socket.error:
                break
            except Exception as e:
                print(f"[Mock FC RX] Error: {e}", flush=True)

    def get_received_messages(self):
        with self.lock:
            return list(self.received_messages)

    def clear_received_messages(self):
        with self.lock:
            self.received_messages.clear()

    def send_packet(self, packet):
        if self.sock:
            self.sock.sendto(packet, (self.bind_ip, self.send_port))

    def next_seq(self):
        s = self.seq
        self.seq = (self.seq + 1) % 256
        return s

    def send_heartbeat(self, custom_mode=0, type_=2, autopilot=12, base_mode=0, system_status=4, mavlink_version=3):
        pkt = pack_heartbeat(self.next_seq(), custom_mode, type_, autopilot, base_mode, system_status, mavlink_version)
        self.send_packet(pkt)

    def send_sys_status(self, voltage_battery, battery_remaining):
        pkt = pack_sys_status(self.next_seq(), voltage_battery, battery_remaining)
        self.send_packet(pkt)

    def send_attitude_quaternion(self, time_boot_ms, q1, q2, q3, q4, rollspeed, pitchspeed, yawspeed):
        pkt = pack_attitude_quaternion(self.next_seq(), time_boot_ms, q1, q2, q3, q4, rollspeed, pitchspeed, yawspeed)
        self.send_packet(pkt)

    def send_local_position_ned(self, time_boot_ms, x, y, z, vx, vy, vz):
        pkt = pack_local_position_ned(self.next_seq(), time_boot_ms, x, y, z, vx, vy, vz)
        self.send_packet(pkt)

    def start_streaming(self, interval=0.1, voltage_battery=16800, battery_remaining=100,
                        q1=1.0, q2=0.0, q3=0.0, q4=0.0, rollspeed=0.0, pitchspeed=0.0, yawspeed=0.0,
                        x=0.0, y=0.0, z=0.0, vx=0.0, vy=0.0, vz=0.0, base_mode=0):
        self.stream_active = True
        self.tx_thread = threading.Thread(
            target=self._stream_loop,
            args=(interval, voltage_battery, battery_remaining, q1, q2, q3, q4, rollspeed, pitchspeed, yawspeed, x, y, z, vx, vy, vz, base_mode),
            daemon=True
        )
        self.tx_thread.start()

    def _stream_loop(self, interval, voltage_battery, battery_remaining, q1, q2, q3, q4, rollspeed, pitchspeed, yawspeed, x, y, z, vx, vy, vz, base_mode):
        start_time = time.time()
        while self.running and self.stream_active:
            try:
                time_boot_ms = int((time.time() - start_time) * 1000) & 0xFFFFFFFF
                # Send Heartbeat
                self.send_heartbeat(base_mode=base_mode)
                # Send Sys Status
                self.send_sys_status(voltage_battery, battery_remaining)
                # Send Attitude
                self.send_attitude_quaternion(time_boot_ms, q1, q2, q3, q4, rollspeed, pitchspeed, yawspeed)
                # Send Position
                self.send_local_position_ned(time_boot_ms, x, y, z, vx, vy, vz)
            except Exception as e:
                print(f"[Mock FC TX] Error: {e}", flush=True)
            time.sleep(interval)

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Mock Flight Controller for SECS E2E tests")
    parser.add_argument("--ip", default="127.0.0.1", help="IP address to bind/send")
    parser.add_argument("--port-rx", type=int, default=14557, help="Port to receive commands")
    parser.add_argument("--port-tx", type=int, default=14540, help="Port to send telemetry")
    parser.add_argument("--rate", type=float, default=10.0, help="Telemetry rate (Hz)")
    parser.add_argument("--voltage", type=int, default=16800, help="Battery voltage in millivolts")
    parser.add_argument("--battery", type=int, default=100, help="Battery remaining percentage")
    args = parser.parse_args()

    fc = MockFlightController(bind_ip=args.ip, bind_port=args.port_rx, send_port=args.port_tx)
    print(f"Starting Mock Flight Controller. Bind: {args.ip}:{args.port_rx}, Send: {args.ip}:{args.port_tx}", flush=True)
    fc.start()
    interval = 1.0 / args.rate
    fc.start_streaming(interval=interval, voltage_battery=args.voltage, battery_remaining=args.battery)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("Stopping Mock Flight Controller...", flush=True)
        fc.stop()
