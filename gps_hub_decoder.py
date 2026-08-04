"""
GPS Hub Module Decoder - matches C gps_mag_module.c logic
Supports multiple GPS modules (MODULE1-5) with hub head byte offsets.

Head byte layout:
  HUB_GPS_HEAD     = 0xA3  -> MODULE1=0xA3, MODULE2=0xA4, MODULE3=0xA5, MODULE4=0xA6, MODULE5=0xA7
  HUB_RTK_HEAD     = 0xB3  -> MODULE1=0xB3, MODULE2=0xB4, ...
  HUB_BATT_HEAD    = 0xC3  -> MODULE1=0xC3, MODULE2=0xC4, ...
  HUB_MAG_HEAD     = 0xD3  -> MODULE1=0xD3, MODULE2=0xD4, ...
  HUB_GPS_EXT_HEAD = 0xE3  -> MODULE1=0xE3, MODULE2=0xE4, ...
"""

import struct

# Protocol constants (matching gps_mag_module.h)
STMF0_2_STMF4 = 0x04

HUB_GPS_HEAD     = 0xA3
HUB_RTK_HEAD     = 0xB3
HUB_BATT_HEAD    = 0xC3
HUB_MAG_HEAD     = 0xD3
HUB_GPS_EXT_HEAD = 0xE3

GPS_MAG_MODULE1 = 0
GPS_MAG_MODULE2 = 1
GPS_MAG_MODULE3 = 2
GPS_MAG_MODULE4 = 3
GPS_MAG_MODULE5 = 4
GPS_MAG_DEVICE_NUM = 5

MAG_LEN           = 6
GPS_LEN           = 42
RTK_EXTENSION_LEN = 56
GPS_EXTENSION_LEN = 41
BATT_LEN          = 12

# Packet type identifiers
PKT_GPS     = 'gps'
PKT_RTK     = 'rtk'
PKT_BATT    = 'batt'
PKT_MAG     = 'mag'
PKT_GPS_EXT = 'gps_ext'

# Build lookup: head_byte -> (pkt_type, msg_len, module_id)
_HEAD_LOOKUP = {}
for _mod in range(GPS_MAG_DEVICE_NUM):
    _HEAD_LOOKUP[HUB_GPS_HEAD + _mod]     = (PKT_GPS,     GPS_LEN,           _mod)
    _HEAD_LOOKUP[HUB_RTK_HEAD + _mod]     = (PKT_RTK,     RTK_EXTENSION_LEN, _mod)
    _HEAD_LOOKUP[HUB_BATT_HEAD + _mod]    = (PKT_BATT,    BATT_LEN,          _mod)
    _HEAD_LOOKUP[HUB_MAG_HEAD + _mod]     = (PKT_MAG,     MAG_LEN,           _mod)
    _HEAD_LOOKUP[HUB_GPS_EXT_HEAD + _mod] = (PKT_GPS_EXT, GPS_EXTENSION_LEN, _mod)

# struct formats for each packet type (little-endian, from byte[2] onward)
# GPS: itow(u32) lon(i32) lat(i32) hMSL(i32) heading(u32, milli-deg) velN(i32) velE(i32) velD(i32) pAcc(u32) vAcc(u32) numSV(u8) gpsFix(u8)
# NOTE: 5th field slot carries heading (0.001 deg / LSB, e.g. 37.8 deg = 37800) on FT_PORTD, not horizontal accuracy.
_FMT_GPS     = struct.Struct('<IiiiIiiiIIBB')
_GPS_FIELDS  = ('itow', 'lon', 'lat', 'hMSL', 'heading', 'velN', 'velE', 'velD', 'pAcc', 'vAcc', 'numSV', 'gpsFix')

# MAG: x(i16) y(i16) z(i16)
_FMT_MAG     = struct.Struct('<hhh')
_MAG_FIELDS  = ('x', 'y', 'z')

# BATT: v_batt(u16) dummy1-5(u16 each)
_FMT_BATT    = struct.Struct('<HHHHHH')
_BATT_FIELDS = ('v_batt', 'dummy1', 'dummy2', 'dummy3', 'dummy4', 'dummy5')

# RTK: accLength(u32) gSpeed(u32) relheading(i32) flag(u32) accheading(u32) accN(u32) accE(u32) accD(u32)
#      relPosLength(i32) relPosN(i32) relPosE(i32) relPosD(i32)
#      relPosHPN(i8) relPosHPE(i8) relPosHPD(i8) reserved10(u8) flags(u8) valid(u8) active(u8) svin_type(u8)
_FMT_RTK     = struct.Struct('<IIiIIIIIiiiibbbBBBBB')
_RTK_FIELDS  = ('accLength', 'gSpeed', 'relheading', 'flag', 'accheading',
                'accN', 'accE', 'accD', 'relPosLength', 'relPosN', 'relPosE', 'relPosD',
                'relPosHPN', 'relPosHPE', 'relPosHPD', 'reserved10',
                'flags', 'valid', 'active', 'svin_type')

# GPS_EXT: pDOP(u16) nano(i32) year(u16) month(u8) day(u8) hour(u8) min(u8) sec(u8)
#          ecefX(i32) ecefY(i32) ecefZ(i32) height(i32) hAcc(u32) vAcc(u32)
#          ecefXHp(i8) ecefYHp(i8) ecefZHp(i8) version(u8)
_FMT_GPS_EXT  = struct.Struct('<HiHBBBBBiiiiIIbbbB')
_GPS_EXT_FIELDS = ('pDOP', 'nano', 'year', 'month', 'day', 'hour', 'min', 'sec',
                   'ecefX', 'ecefY', 'ecefZ', 'height', 'hAcc', 'vAcc',
                   'ecefXHp', 'ecefYHp', 'ecefZHp', 'version')

_PARSERS = {
    PKT_GPS:     (_FMT_GPS,     _GPS_FIELDS),
    PKT_RTK:     (_FMT_RTK,     _RTK_FIELDS),
    PKT_BATT:    (_FMT_BATT,    _BATT_FIELDS),
    PKT_MAG:     (_FMT_MAG,     _MAG_FIELDS),
    PKT_GPS_EXT: (_FMT_GPS_EXT, _GPS_EXT_FIELDS),
}


class GpsHubDecoder:
    """
    Buffer-based decoder matching C gps_mag_module_receive_data().
    Feed raw serial bytes via feed(). Yields (pkt_type, module_id, data_dict) tuples.
    """

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data):
        """Feed raw bytes (bytes/bytearray). Returns list of (pkt_type, module_id, data_dict)."""
        self._buf.extend(data)
        results = []

        while len(self._buf) >= 2:
            # scan for sync byte
            try:
                sync_pos = self._buf.index(STMF0_2_STMF4)
            except ValueError:
                self._buf.clear()
                break

            # discard bytes before sync
            if sync_pos > 0:
                del self._buf[:sync_pos]

            # need at least 2 bytes: sync + head
            if len(self._buf) < 2:
                break

            head = self._buf[1]
            lookup = _HEAD_LOOKUP.get(head)
            if lookup is None:
                # unknown head, skip this sync byte
                del self._buf[:1]
                continue

            pkt_type, msg_len, module_id = lookup
            total_len = msg_len + 4  # 2 header + msg_len payload + 2 checksum

            if len(self._buf) < total_len:
                break  # wait for more data

            pkt = self._buf[:total_len]

            # checksum: CK_A/CK_B over bytes [0..msg_len+1]
            ck_a = 0
            ck_b = 0
            for i in range(msg_len + 2):
                ck_a = (ck_a + pkt[i]) & 0xFF
                ck_b = (ck_b + ck_a) & 0xFF

            if ck_a == pkt[msg_len + 2] and ck_b == pkt[msg_len + 3]:
                # parse payload starting at byte[2]
                fmt, fields = _PARSERS[pkt_type]
                payload = bytes(pkt[2:2 + msg_len])
                values = fmt.unpack(payload)
                data_dict = dict(zip(fields, values))
                results.append((pkt_type, module_id, data_dict))
                del self._buf[:total_len]
            else:
                # bad checksum, skip sync byte and try again
                del self._buf[:1]

        return results
