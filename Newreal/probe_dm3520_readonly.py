"""Read only DM3520-1EC registers on the single-motor bench, CANable in ONE-SHOT."""
import argparse
import json
import socket
import struct
import subprocess
import time

CAN0 = 'can0'
HOST_REQUEST_ID = 0x7ff
MOTOR_ID = 0x01
READ_OPCODE = 0x33
REGISTERS = ((0x0e, 'sw_ver'), (0x0a, 'CTRL_MODE'), (0x09, 'TIMEOUT'))
SETTINGS = (*REGISTERS, (0x0d, 'hw_ver'), (0x24, 'sub_ver'),
            (0x07, 'MST_ID'), (0x23, 'can_br'), (0x06, 'MAX_SPD'),
            (0x04, 'ACC'), (0x05, 'DEC'))
FLOAT_REGISTERS = {0x04, 0x05, 0x06}
CAN_FRAME = struct.Struct('=IB3x8s')
CAN_RAW_ERR_FILTER = 2  # Linux uapi: linux/can/raw.h.
CAN_ERR_FLAG = 0x20000000
CAN_ERR_MASK = 0x1fffffff
CAN_ERR_TX_TIMEOUT = 0x00000001
CAN_ERR_LOSTARB = 0x00000002
CAN_ERR_CRTL = 0x00000004
CAN_ERR_PROT = 0x00000008
CAN_ERR_TRX = 0x00000010
CAN_ERR_ACK = 0x00000020
CAN_ERR_BUSOFF = 0x00000040
CAN_ERR_BUSERROR = 0x00000080
CAN_ERR_RESTARTED = 0x00000100

CAN_ERR_CRTL_RX_OVERFLOW = 0x01
CAN_ERR_CRTL_TX_OVERFLOW = 0x02
CAN_ERR_CRTL_RX_WARNING = 0x04
CAN_ERR_CRTL_TX_WARNING = 0x08
CAN_ERR_CRTL_RX_PASSIVE = 0x10
CAN_ERR_CRTL_TX_PASSIVE = 0x20
CAN_ERR_CRTL_ACTIVE = 0x40

_CAN_ERR_NAMES = (
    (CAN_ERR_TX_TIMEOUT, 'TX_TIMEOUT'),
    (CAN_ERR_LOSTARB, 'LOSTARB'),
    (CAN_ERR_CRTL, 'CRTL'),
    (CAN_ERR_PROT, 'PROT'),
    (CAN_ERR_TRX, 'TRX'),
    (CAN_ERR_ACK, 'ACK'),
    (CAN_ERR_BUSOFF, 'BUSOFF'),
    (CAN_ERR_BUSERROR, 'BUSERROR'),
    (CAN_ERR_RESTARTED, 'RESTARTED'),
)
_CAN_CRTL_NAMES = (
    (CAN_ERR_CRTL_RX_OVERFLOW, 'RX_OVERFLOW'),
    (CAN_ERR_CRTL_TX_OVERFLOW, 'TX_OVERFLOW'),
    (CAN_ERR_CRTL_RX_WARNING, 'RX_WARNING'),
    (CAN_ERR_CRTL_TX_WARNING, 'TX_WARNING'),
    (CAN_ERR_CRTL_RX_PASSIVE, 'RX_PASSIVE'),
    (CAN_ERR_CRTL_TX_PASSIVE, 'TX_PASSIVE'),
    (CAN_ERR_CRTL_ACTIVE, 'ACTIVE'),
)


def describe_can_error(cid, data):
    """Format a Linux SocketCAN error frame with decoded mask and CRTL flags."""
    mask = cid & CAN_ERR_MASK
    flags = [name for bit, name in _CAN_ERR_NAMES if mask & bit]
    detail = '|'.join(flags) if flags else 'UNKNOWN'
    if mask & CAN_ERR_CRTL and len(data) > 1:
        ctrl = data[1]
        ctrl_flags = [name for bit, name in _CAN_CRTL_NAMES if ctrl & bit]
        detail += f"({','.join(ctrl_flags) if ctrl_flags else 'UNSPEC'})"
    return f'CAN error {mask:#x} [{detail}] data={data.hex(" ")}'


def handle_can_error(cid, data, warn=True):
    """Raise on fatal CAN bus faults; ignore recovery-to-active and warn on CRTL warnings."""
    mask = cid & CAN_ERR_MASK
    ctrl = data[1] if len(data) > 1 else 0
    if mask == CAN_ERR_CRTL and ctrl == CAN_ERR_CRTL_ACTIVE:
        return
    if mask == CAN_ERR_RESTARTED:
        return
    message = describe_can_error(cid, data)
    fatal_mask = (
        CAN_ERR_TX_TIMEOUT | CAN_ERR_LOSTARB | CAN_ERR_PROT
        | CAN_ERR_TRX | CAN_ERR_ACK | CAN_ERR_BUSOFF | CAN_ERR_BUSERROR
    )
    passive_mask = CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE
    if (mask & fatal_mask) or (mask & CAN_ERR_CRTL and (ctrl & passive_mask)):
        if mask & CAN_ERR_ACK:
            message += ' (no ACK: check motor power, e-stop, and CAN wiring/termination)'
        raise RuntimeError(message)
    if mask & CAN_ERR_CRTL:
        if warn:
            print(f'WARNING: {message}', flush=True)
        return
    raise RuntimeError(message)


def request(rid):
    return CAN_FRAME.pack(HOST_REQUEST_ID, 8, struct.pack('<HBBI', MOTOR_ID, READ_OPCODE, rid, 0))


def decode(packet, rid):
    can_id, length, data = CAN_FRAME.unpack(packet)
    if can_id & CAN_ERR_FLAG:
        return 'error', (can_id & CAN_ERR_MASK, data.hex(' '))
    if can_id > 0x7ff or length != 8:
        return 'unrelated', None
    motor_id, operation, register, value = struct.unpack('<HBBI', data)
    if (motor_id, operation, register) != (MOTOR_ID, READ_OPCODE, rid):
        return 'unrelated', None
    return 'reply', (can_id, value)


def verify_link():
    links = json.loads(subprocess.check_output(['ip', '-j', '-details', 'link', 'show', 'dev', CAN0]))
    link, = links
    config = link.get('linkinfo', {})
    settings = config.get('info_data', {})
    if (config.get('info_kind') != 'can' or 'UP' not in link.get('flags', [])
            or link.get('mtu') != 16 or set(settings.get('ctrlmode', [])) != {'ONE-SHOT'}
            or settings.get('state') != 'ERROR-ACTIVE' or settings.get('restart_ms') != 0
            or settings.get('bittiming', {}).get('bitrate') != 1_000_000):
        raise RuntimeError('Expected Classic CAN UP, ERROR-ACTIVE, 1 Mbit/s, ONE-SHOT only')


def probe(settings=False):
    verify_link()
    registers, cycles = (SETTINGS, 1) if settings else (REGISTERS, 3)
    expected = {}
    error_count = 0
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
        can.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_ERR_FILTER, struct.pack('=I', CAN_ERR_MASK))
        can.bind((CAN0,))
        can.settimeout(0.1)
        for cycle in range(1, cycles + 1):
            for rid, name in registers:
                can.send(request(rid))
                deadline = time.monotonic() + 0.5
                kind = None
                while time.monotonic() < deadline:
                    can.settimeout(max(0.001, deadline - time.monotonic()))
                    try:
                        kind, result = decode(can.recv(CAN_FRAME.size), rid)
                    except TimeoutError:
                        break
                    if kind == 'error':
                        error_count += 1
                        mask, payload = result
                        print(f'{cycle}: {name} CAN error mask={mask:#010x} data={payload}', flush=True)
                        if mask & 0x40:  # CAN_ERR_BUSOFF
                            raise RuntimeError('bus-off; no remaining requests sent')
                    elif kind == 'reply':
                        can_id, value = result
                        display = struct.unpack('<f', struct.pack('<I', value))[0] if rid in FLOAT_REGISTERS else value
                        print(f'{cycle}: {name} reply={can_id:#05x} raw={value:#010x} ({display})', flush=True)
                        if expected.setdefault(name, result) != result:
                            raise RuntimeError(f'{name}: reply differs between runs')
                        break
                else:
                    raise RuntimeError(f'{name}: no matched reply; no remaining requests sent')
                if kind != 'reply':
                    raise RuntimeError(f'{name}: no matched reply; no remaining requests sent')
                time.sleep(0.05)
    print(f'Completed {cycles} read cycle(s), {len(registers) * cycles} requests; '
          f'CAN errors observed: {error_count}', flush=True)
    return 2 if error_count else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--powered-single-motor', action='store_true', required=True,
                        help='confirm only the fixed single-motor bench is connected and powered')
    parser.add_argument('--settings', action='store_true', help='read the extended settings once')
    args = parser.parse_args()
    try:
        raise SystemExit(probe(args.settings))
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f'Probe stopped: {error}\n')


if __name__ == '__main__':
    main()
