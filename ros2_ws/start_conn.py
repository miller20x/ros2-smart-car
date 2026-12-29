#!/usr/bin/env python3
"""ESP32-S3 WiFi TCP/UDP <-> virtual serial (socat) bridge for ROS 2 Humble."""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import socket
import subprocess as sp
import sys
from threading import Thread
import time

import serial


def update_yaml_key(path: Path, key: str, value: str) -> bool:
    """Replace a YAML key's quoted string value in place while keeping comments."""
    if not path.exists():
        return False
    text = path.read_text(encoding='utf-8')
    pattern = rf'(^[ \t]*{re.escape(key)}:[ \t]*)(".*?"|\'.*?\'|[^\s#]+)'
    new_text, count = re.subn(pattern, rf'\g<1>"{value}"', text, flags=re.MULTILINE)
    if count > 0:
        path.write_text(new_text, encoding='utf-8', newline='\n')
        return True
    return False


def connect_esp32_car(local_port: int, toaddr: tuple, device_type: str) -> None:
    message = json.dumps({'port': local_port, 'type': device_type})
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(5.0)
        try:
            sock.connect(toaddr)
            sock.sendall(message.encode('ascii'))
            print(f'Sent JSON config to {toaddr}: {message}')
            response = sock.recv(1024)
            print(f'ESP32 response [{device_type}]: {response.decode(errors="replace")}')
        except OSError as exc:
            raise RuntimeError(f'Failed to reach ESP32 at {toaddr[0]}:{toaddr[1]}') from exc


class Communication:
    def __init__(self, serial_port: str, tcpaddr: tuple, device_type: str, quiet: bool = False):
        self.seri = serial.Serial(serial_port, timeout=0.01)
        self.tcpaddr = tcpaddr
        self.device_type = device_type
        self.quiet = quiet
        self.last_addr = None
        self.running = False

    def start(self):
        self.running = True
        threads = [
            Thread(target=self.socket_to_serial, daemon=True),
            Thread(target=self.serial_to_socket, daemon=True),
        ]
        for th in threads:
            th.start()
        return threads

    def stop(self):
        self.running = False
        try:
            self.seri.close()
        except Exception:
            pass

    def socket_to_serial(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('0.0.0.0', 0))
            port = sock.getsockname()[1]
            sock.settimeout(5.0)
            print(f'[{self.device_type}] UDP socket bound to port {port}')
            try:
                connect_esp32_car(port, self.tcpaddr, self.device_type)
            except RuntimeError as exc:
                print(f'[{self.device_type}] Initial connect warning: {exc}')

            while self.running:
                try:
                    message, self.last_addr = sock.recvfrom(2048)
                    if self.running:
                        self.seri.write(message)
                        if not self.quiet and message:
                            print(f'[{self.device_type}] ESP32 -> serial: {len(message)} B (0x{message[0]:02x})')
                except socket.timeout:
                    if not self.running:
                        break
                    try:
                        connect_esp32_car(port, self.tcpaddr, self.device_type)
                        print(f'[{self.device_type}] Reconnected to {self.tcpaddr}')
                    except RuntimeError as exc:
                        print(f'[{self.device_type}] Reconnect failed: {exc}')
                except OSError:
                    break

    def serial_to_socket(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            buf = b''
            while self.running:
                try:
                    waiting = self.seri.in_waiting
                    chunk = self.seri.read(waiting if waiting > 0 else 1)
                except OSError:
                    break
                if chunk:
                    buf += chunk
                if self.last_addr is not None and buf:
                    try:
                        sock.sendto(buf, self.last_addr)
                        if not self.quiet:
                            print(f'[{self.device_type}] serial -> ESP32: {buf.hex()}')
                    except OSError:
                        pass
                    buf = b''


def main():
    parser = argparse.ArgumentParser(description='ROS 2 ESP32-S3 virtual serial bridge')
    parser.add_argument('--ip', default='192.168.64.114', help='ESP32-S3 IP address')
    parser.add_argument('--port', type=int, default=8080, help='ESP32-S3 TCP config port')
    parser.add_argument(
        '--ws-dir',
        default=str(Path(__file__).resolve().parent),
        help='ROS 2 workspace root directory',
    )
    parser.add_argument('--quiet', action='store_true', help='Reduce packet logging')
    args = parser.parse_args()

    ws_dir = Path(args.ws_dir).resolve()
    pts_dir = ws_dir / 'pts'
    pts_dir.mkdir(parents=True, exist_ok=True)

    serial_ports = {
        'lidar': (str(pts_dir / 'pts0'), str(pts_dir / 'pts1')),
        'chassis': (str(pts_dir / 'pts2'), str(pts_dir / 'pts3')),
    }

    # Remove stale symlinks if present
    for pair in serial_ports.values():
        for p in pair:
            pp = Path(p)
            if pp.is_symlink() or pp.exists():
                pp.unlink()

    vserial_popens = [
        sp.Popen(
            ['socat', f'pty,raw,echo=0,link={pair[0]}', f'pty,raw,echo=0,link={pair[1]}'],
            stdout=sp.DEVNULL,
            stderr=sp.DEVNULL,
        )
        for pair in serial_ports.values()
    ]

    def cleanup():
        for proc in vserial_popens:
            if proc.poll() is None:
                proc.terminate()
        for proc in vserial_popens:
            try:
                proc.wait(timeout=2.0)
            except sp.TimeoutExpired:
                proc.kill()

    # Wait until all virtual serial links exist (5s timeout)
    deadline = time.time() + 5.0
    while not all(Path(p).exists() for pair in serial_ports.values() for p in pair):
        if any(proc.poll() is not None for proc in vserial_popens):
            cleanup()
            raise RuntimeError('socat exited unexpectedly while creating virtual serial ports')
        if time.time() > deadline:
            cleanup()
            raise RuntimeError('Timed out waiting for socat virtual serial ports')
        time.sleep(0.05)

    # Update YAML configs in both src/ and install/ (if already built)
    chassis_yamls = [
        ws_dir / 'src/chassis_bringup/config/chassis_params.yaml',
        ws_dir / 'install/chassis_bringup/share/chassis_bringup/config/chassis_params.yaml',
    ]
    lidar_yamls = [
        ws_dir / 'src/ydlidar_ros_driver/config/X2.yaml',
        ws_dir / 'install/ydlidar_ros_driver/share/ydlidar_ros_driver/config/X2.yaml',
    ]

    for ypath in chassis_yamls:
        if update_yaml_key(ypath, 'usart_port_name', serial_ports['chassis'][1]):
            print(f'Updated {ypath} -> {serial_ports["chassis"][1]}')
    for ypath in lidar_yamls:
        if update_yaml_key(ypath, 'port', serial_ports['lidar'][1]):
            print(f'Updated {ypath} -> {serial_ports["lidar"][1]}')

    comms = {
        'lidar': Communication(serial_ports['lidar'][0], (args.ip, args.port), 'lidar', args.quiet),
        'chassis': Communication(serial_ports['chassis'][0], (args.ip, args.port), 'chassis', args.quiet),
    }

    stopping = False

    def handle_signal(signum, _frame):
        nonlocal stopping
        stopping = True
        print(f'\nReceived signal {signum}, shutting down bridge...')

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    thread_groups = {name: c.start() for name, c in comms.items()}
    print(f'Bridge ready -> ESP32 {args.ip}:{args.port}')
    print(f'  lidar   : {serial_ports["lidar"][1]}')
    print(f'  chassis : {serial_ports["chassis"][1]}')

    try:
        while not stopping:
            for name, group in thread_groups.items():
                if not all(th.is_alive() for th in group):
                    raise RuntimeError(f'{name} bridge thread exited unexpectedly')
            time.sleep(0.2)
    finally:
        for c in comms.values():
            c.stop()
        cleanup()
        print('Bridge stopped cleanly.')


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
