#!/usr/bin/env python3
'''Run an isolated, finite DF200 SITL transition experiment; never uses hardware.'''
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import time

from pymavlink import mavutil

ROOT = Path(__file__).resolve().parents[2]
HOME = (-35.3632621, 149.1652374, 584.09, 353.0)


def mission(altitude, takeoff_command, route_km=6):
    lat, lon, amsl, bearing = HOME
    def point(distance):
        return (lat + math.degrees(distance * math.cos(math.radians(bearing)) / 6378137),
                lon + math.degrees(distance * math.sin(math.radians(bearing)) / (6378137 * math.cos(math.radians(lat)))))
    items = [(0, 16, lat, lon, amsl), (3, takeoff_command, lat, lon, altitude)]
    # route-km is the approximate round-trip distance, with the far waypoint
    # at half range and a midpoint waypoint on the outbound leg.
    for distance in (route_km * 250, route_km * 500 - 1000):
        a, b = point(distance)
        items.append((3, 16, a, b, altitude))
    items.append((3, 85, lat, lon, 0))
    return items


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--case', required=True)
    ap.add_argument('--altitude', type=float, default=100)
    ap.add_argument('--takeoff-command', type=int, default=84, choices=(22, 84))
    ap.add_argument('--param', action='append', default=[])
    ap.add_argument('--duration', type=float, default=280, help='Simulation seconds after arming')
    ap.add_argument('--speedup', type=float, default=5)
    ap.add_argument('--mass', type=float, default=None,
                    help='override flight mass (kg); updates df200.json base mass for QuadPlane x1.5 scaling')
    ap.add_argument('--home', default='-35.3632621,149.1652374,0,353.0',
                    help='lat,lon,altitude_msl,bearing_deg')
    ap.add_argument('--route-km', type=float, default=6,
                    help='straight outbound waypoint distance before VTOL landing (default 6)')
    args = ap.parse_args()
    global HOME
    HOME = tuple(float(v) for v in args.home.split(','))
    if len(HOME) != 4:
        ap.error('--home requires lat,lon,altitude_msl,bearing_deg')
    out = ROOT / 'docs/test_data/20261208_df200_transition' / args.case
    out.mkdir(parents=True, exist_ok=False)
    (out / 'scripts').mkdir()
    shutil.copy2(ROOT / 'scripts/df200_motor_matrix.lua', out / 'scripts/df200_motor_matrix.lua')
    shutil.copy2(ROOT / 'Tools/autotest/models/df200.json', out / 'df200.json')
    model_text = (out / 'df200.json').read_text()
    model_data = json.loads('\n'.join(line for line in model_text.splitlines()
                                       if not line.lstrip().startswith('#')))
    if args.mass is not None:
        model_data['mass'] = args.mass / 1.5
        comments = '\n'.join(line for line in model_text.splitlines()
                              if line.lstrip().startswith('#'))
        (out / 'df200.json').write_text(comments + '\n' + json.dumps(model_data, indent=4) + '\n')
    for filename in ('quadplane.parm', 'quadplane-df200.parm'):
        shutil.copy2(ROOT / 'Tools/autotest/default_params' / filename, out / filename)
    overrides = dict(pair.split('=', 1) for pair in args.param)
    # Logging/RC transport only; control gains remain exactly as the baseline.
    overrides.update({'LOG_DISARMED': '1', 'LOG_FILE_DSRMROT': '0'})
    overlay = out / 'overrides.parm'
    overlay.write_text(''.join(k + ' ' + v + '\n' for k, v in overrides.items()))
    items = mission(args.altitude, args.takeoff_command, args.route_km)
    lines = ['QGC WPL 110']
    for i, (frame, command, lat, lon, alt) in enumerate(items):
        lines.append(f'{i}\t0\t{frame}\t{command}\t0\t0\t0\t0\t{lat:.8f}\t{lon:.8f}\t{alt:.3f}\t1')
    (out / 'mission.waypoints').write_text('\n'.join(lines) + '\n')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    link = mavutil.mavlink_connection(f'udpin:127.0.0.1:{port}', source_system=255)
    command = [str(ROOT / 'build/sitl/bin/arduplane'), '-w', '-I20', '--sysid', '1',
               '--model', 'quadplane-df200:df200.json',
               '--home', ','.join(str(x) for x in HOME), '--speedup', str(args.speedup),
               '--serial0', f'udpclient:127.0.0.1:{port}',
               '--defaults', 'quadplane.parm,quadplane-df200.parm,overrides.parm']
    sidepaths = [Path('/tmp/df200_' + name + '.log') for name in ('rotor', 'aero', 'dyn', 'mix')]
    offsets = {str(p): p.stat().st_size if p.exists() else 0 for p in sidepaths}
    result = {'invocation': [sys.executable, *sys.argv],
              'flight_mass_kg': model_data['mass'] * 1.5,
              'home': HOME, 'route_km': args.route_km,
              'command': command, 'overrides': overrides, 'altitude': args.altitude,
              'input_sha256': {str(p.relative_to(out)): hashlib.sha256(p.read_bytes()).hexdigest()
                               for p in [out / 'df200.json', out / 'quadplane.parm',
                                         out / 'quadplane-df200.parm', overlay,
                                         out / 'scripts/df200_motor_matrix.lua', out / 'mission.waypoints']},
              'binary_sha256': hashlib.sha256((ROOT / 'build/sitl/bin/arduplane').read_bytes()).hexdigest(),
              'texts': [], 'samples': [], 'status': 'STARTING'}
    stdout = (out / 'sitl.stdout.log').open('w')
    process = subprocess.Popen(command, cwd=out, stdout=stdout, stderr=subprocess.STDOUT)
    result['pid'] = process.pid
    started = time.monotonic()
    boot = 0.0
    last_rc = 0.0
    matrix = False
    ekf = False
    armed = False
    latest = {}
    def receive(timeout=0.2):
        nonlocal boot, last_rc, matrix, ekf, armed
        now = time.monotonic()
        if now - last_rc > 0.1:
            link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            # Neutral sticks, AUTO mode switch; no physical RC/UDP broadcast.
            link.mav.rc_channels_override_send(1, 1, 1500, 1500, 1500, 1500, 1800, 1000, 1000, 1800)
            last_rc = now
        msg = link.recv_match(blocking=True, timeout=timeout)
        if process.poll() is not None:
            raise RuntimeError('SITL exited unexpectedly')
        if msg is None or msg.get_srcSystem() != 1:
            return msg
        typ = msg.get_type()
        if hasattr(msg, 'time_boot_ms'):
            boot = max(boot, msg.time_boot_ms / 1000)
        if typ == 'STATUSTEXT':
            result['texts'].append({'boot': boot, 'text': msg.text})
            print(args.case, round(boot, 2), msg.text, flush=True)
            matrix |= 'static ZeroOneM9 matrix loaded' in msg.text
            ekf |= 'AHRS: EKF3 active' in msg.text
        elif typ == 'HEARTBEAT':
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif typ == 'ATTITUDE':
            latest.update(roll=math.degrees(msg.roll), pitch=math.degrees(msg.pitch))
        elif typ == 'GLOBAL_POSITION_INT':
            latest.update(alt=msg.relative_alt / 1000, vz=-msg.vz / 100)
        elif typ == 'VFR_HUD':
            latest.update(airspeed=msg.airspeed, throttle=msg.throttle)
            result['samples'].append(dict(boot=boot, **latest))
        return msg
    def cmd_long(command_id, *params):
        link.mav.command_long_send(1, 1, command_id, 0, *(list(params) + [0] * (7-len(params))))
    try:
        while time.monotonic() - started < 45:
            msg = receive()
            if msg and msg.get_type() == 'HEARTBEAT':
                link.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
            if matrix and ekf and boot > 20:
                break
        else:
            raise RuntimeError('Startup did not reach matrix/EKF ready')
        link.mav.mission_count_send(1, 1, len(items))
        deadline = time.monotonic() + 15
        uploaded = False
        while time.monotonic() < deadline:
            msg = receive()
            if msg is None: continue
            if msg.get_type() in ('MISSION_REQUEST_INT', 'MISSION_REQUEST'):
                frame, cid, lat, lon, alt = items[msg.seq]
                link.mav.mission_item_int_send(1, 1, msg.seq, frame, cid, 0, 1, 0, 0, 0, 0, round(lat*1e7), round(lon*1e7), alt)
            elif msg.get_type() == 'MISSION_ACK':
                assert msg.type == 0, msg
                uploaded = True
                break
        assert uploaded, 'Mission upload timed out'
        link.mav.mission_set_current_send(1, 1, 1)
        link.mav.set_mode_send(1, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 10)
        for _ in range(10): receive()
        cmd_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        arm_deadline = time.monotonic() + 10
        while not armed and time.monotonic() < arm_deadline: receive()
        assert armed, 'Arming rejected'
        arm_boot = boot
        result['arm_boot'] = arm_boot
        result['status'] = 'RUNNING'
        reached_alt = False
        while boot - arm_boot < args.duration and time.monotonic() - started < 300:
            msg = receive()
            reached_alt |= latest.get('alt', 0) > 10
            if msg and msg.get_type() == 'STATUSTEXT' and 'SIM Hit ground' in msg.text:
                # The simulator reports this on a normal VTOL touchdown too.
                landing = any('Land final started' in event['text'] for event in result['texts'])
                result['touchdown'] = {'boot': boot, 'text': msg.text, **latest}
                if not landing or abs(latest.get('vz', 100)) > 2:
                    result['status'] = 'HIT_GROUND'; break
            if reached_alt and not armed:
                result['status'] = 'LANDED_DISARMED'; break
            if reached_alt and (abs(latest.get('roll', 0)) > 85 or abs(latest.get('pitch', 0)) > 85):
                result['status'] = 'ATTITUDE_ABORT'; break
        else:
            result['status'] = 'DURATION_LIMIT'
        result['last_boot'] = boot
        result['final'] = latest
    except Exception as ex:
        result['status'] = 'ERROR'
        result['error'] = repr(ex)
        raise
    finally:
        # Stop only this subprocess; do not leave armed simulators running.
        process.terminate()
        try: process.wait(timeout=5)
        except subprocess.TimeoutExpired: process.kill(); process.wait()
        stdout.close(); link.close()
        result['side_log_offsets'] = offsets
        for p in sidepaths:
            if p.exists():
                with p.open('rb') as src, (out / p.name).open('wb') as dst:
                    src.seek(offsets[str(p)]); shutil.copyfileobj(src, dst)
        result['elapsed_wall_s'] = time.monotonic() - started
        (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(args.case, result['status'], result.get('final'), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
