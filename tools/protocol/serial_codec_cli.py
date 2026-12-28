#!/usr/bin/env python3
"""USB 转串口 v2 协议编解码与基准测试向量自检命令行工具。"""
import argparse
import json
import struct

SOF = 0xA5
VERSION = 0x02
MAX_PAYLOAD = 32

_CRC_NIBBLE = (
    0x0000, 0xCC01, 0xD801, 0x1400, 0xF001, 0x3C00, 0x2800, 0xE401,
    0xA001, 0x6C00, 0x7800, 0xB401, 0x5000, 0x9C01, 0x8801, 0x4400,
)

GOLDEN_VECTORS = {
    'wheels': 'A502121E39300000FFFF18FCFFFFB80B0000F401000090EEFEFF0000000039300000141F',
    'velocity': 'A50201090100012C016AFFDC05DB01',
    'gripper': 'A50202092A000000020CFEDC052290',
    'telemetry': 'A502101C39300000DC05000012FDFFFF460CFA009CFFF401EF01C05D0CFE07025CCC',
    'gripper_ack': 'A50211072A000000020CFEFEF9',
}


class UnsupportedFrameError(ValueError):
    """帧边界及 CRC 有效，但消息类型或其载荷长度未定义。"""


def crc16_ibm(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        crc = (crc >> 4) ^ _CRC_NIBBLE[crc & 0x0F]
        crc = (crc >> 4) ^ _CRC_NIBBLE[crc & 0x0F]
    return crc


def pack_frame(msg_id: int, payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f'payload too long: {len(payload)} > {MAX_PAYLOAD}')
    body = bytes((VERSION, msg_id, len(payload))) + payload
    crc = crc16_ibm(body)
    return bytes((SOF,)) + body + struct.pack('<H', crc)


def unpack_frame(raw_hex: str) -> dict:
    raw = bytes.fromhex(raw_hex.strip())
    if len(raw) < 6 or raw[0] != SOF or raw[1] != VERSION:
        raise ValueError('invalid SOF or protocol version')
    msg_id, length = raw[2], raw[3]
    if length > MAX_PAYLOAD:
        raise ValueError(f'payload too long: {length} > {MAX_PAYLOAD}')
    if len(raw) != 6 + length:
        raise ValueError(f'length mismatch: expected {6 + length}, got {len(raw)}')
    expected_crc = crc16_ibm(raw[1:4 + length])
    actual_crc = struct.unpack_from('<H', raw, 4 + length)[0]
    if expected_crc != actual_crc:
        raise ValueError(f'CRC mismatch: expected 0x{expected_crc:04X}, got 0x{actual_crc:04X}')
    payload = raw[4:4 + length]
    if msg_id == 0x01 and length == 9:
        seq, mode, vx, vy, wz = struct.unpack('<HBhhh', payload)
        return {'type': 'velocity', 'seq': seq, 'mode': mode,
                'vx_mps': vx / 1000.0, 'vy_mps': vy / 1000.0, 'wz_rad_s': wz / 1000.0}
    if msg_id == 0x02 and length == 9:
        req_id, action, target, timeout = struct.unpack('<IBhH', payload)
        return {'type': 'gripper', 'req_id': req_id, 'action': action,
                'target_deg': target / 10.0, 'timeout_ms': timeout}
    if msg_id == 0x10 and length == 28:
        stamp, x, y, yaw, vx, vy, wz, gz, batt, pos, flags, gripper = struct.unpack(
            '<IiihhhhhHhBB', payload)
        return {'type': 'telemetry', 'stamp_ms': stamp,
                'odom_x_m': x / 1000.0, 'odom_y_m': y / 1000.0, 'yaw_rad': yaw / 1000.0,
                'vx_mps': vx / 1000.0, 'vy_mps': vy / 1000.0, 'wz_rad_s': wz / 1000.0,
                'gyro_z_rad_s': gz / 1000.0, 'battery_v': batt / 1000.0,
                'gripper_pos_deg': pos / 10.0, 'flags': flags, 'gripper_state': gripper}
    if msg_id == 0x12 and length == 30:
        stamp, seq, *values = struct.unpack('<IH6i', payload)
        return {'type': 'wheels', 'stamp_ms': stamp, 'command_seq': seq,
                'angle_rad': [v / 1000 for v in values[:3]],
                'rate_rad_s': [v / 1000 for v in values[3:]]}
    if msg_id == 0x11 and length == 7:
        req_id, status, pos = struct.unpack('<IBh', payload)
        return {'type': 'gripper_ack', 'req_id': req_id, 'status': status,
                'gripper_pos_deg': pos / 10.0}
    raise UnsupportedFrameError(f'unsupported msg_id=0x{msg_id:02X} len={length}')


def self_test() -> None:
    """校验五组协议 v2 基准帧的编解码往返一致性。"""
    vel = pack_frame(0x01, struct.pack('<HBhhh', 1, 1, 300, -150, 1500)).hex().upper()
    assert vel == GOLDEN_VECTORS['velocity'], f'velocity mismatch: {vel}'
    grp = pack_frame(0x02, struct.pack('<IBhH', 42, 2, -500, 1500)).hex().upper()
    assert grp == GOLDEN_VECTORS['gripper'], f'gripper mismatch: {grp}'
    tlm = pack_frame(0x10, struct.pack(
        '<IiihhhhhHhBB', 12345, 1500, -750, 3142, 250, -100, 500, 495, 24000, -500, 0x07, 2
    )).hex().upper()
    assert tlm == GOLDEN_VECTORS['telemetry'], f'telemetry mismatch: {tlm}'
    ack = pack_frame(0x11, struct.pack('<IBh', 42, 2, -500)).hex().upper()
    assert ack == GOLDEN_VECTORS['gripper_ack'], f'gripper_ack mismatch: {ack}'
    wheels = struct.pack('<IH6i', 12345, 65535, -1000, 3000, 500, -70000, 0, 12345)
    assert pack_frame(0x12, wheels).hex().upper() == GOLDEN_VECTORS['wheels']
    for name, vec in GOLDEN_VECTORS.items():
        decoded = unpack_frame(vec)
        assert decoded['type'] == name
    assert unpack_frame(GOLDEN_VECTORS['wheels']) == {
        'type': 'wheels', 'stamp_ms': 12345, 'command_seq': 65535,
        'angle_rad': [-1.0, 3.0, 0.5], 'rate_rad_s': [-70.0, 0.0, 12.345],
    }
    print('serial_codec_cli self-test PASSED (5 golden vectors verified)')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='cmd', required=True)
    sub.add_parser('self-test', help='verify v2 golden vectors')
    dec = sub.add_parser('decode', help='decode raw v2 hex frame')
    dec.add_argument('hex_frame')
    args = parser.parse_args()
    if args.cmd == 'self-test':
        self_test()
    else:
        print(json.dumps(unpack_frame(args.hex_frame), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
