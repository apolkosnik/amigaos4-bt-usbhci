#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Adam Polkosnik
"""Write the AHI audio mode file (DEVS:AudioModes/BLUETOOTH) for btaudio.audio.

IFF FORM AHIM: AUDN = driver name (C string), then one AUDM per mode: a big
endian TagItem list ending in TAG_DONE, followed by the mode name; the
AHIDB_Name tag holds the name's offset from the start of the AUDM data
(ahi.device relocates it).
usage: python3 -I mkmodes.py <out>
"""
import struct
import sys

TAG_USER = 0x80000000
TB = TAG_USER
TBR = TAG_USER | 0x8000
AHIDB_AudioID = TB + 100
AHIDB_Volume = TB + 103
AHIDB_Panning = TB + 104
AHIDB_Stereo = TB + 105
AHIDB_HiFi = TB + 106
AHIDB_PingPong = TB + 107
AHIDB_Name = TBR + 109
AHIDB_Record = TB + 114
AHIDB_FullDuplex = TB + 129
AHIDB_Realtime = TB + 125

HWID = 0x00F5  # not an allocated AHI hardware ID; local use (macmini.audio is 0x00F4)

MODES = [
    (HWID << 16 | 0x0001, 'Bluetooth:16 bit stereo++', True, True),
]


def chunk(cid, data):
    """IFF chunk: the size excludes the pad byte that keeps chunks even"""
    return cid + struct.pack('>I', len(data)) + data + (b'\0' if len(data) & 1 else b'')


def audm(aid, name, stereo, pan):
    tags = [
        (AHIDB_AudioID, aid),
        (AHIDB_Volume, 1),
        (AHIDB_Panning, 1 if pan else 0),
        (AHIDB_Stereo, 1 if stereo else 0),
        (AHIDB_HiFi, 0),
        (AHIDB_PingPong, 1),
        (AHIDB_Record, 0),
        (AHIDB_FullDuplex, 0),
        (AHIDB_Realtime, 1),
        (AHIDB_Name, None),
    ]
    size = (len(tags) + 1) * 8 - 4  # TAG_DONE is one long, as in CloneAudioModes
    out = b''
    for t, v in tags:
        out += struct.pack('>II', t, size if v is None else v)
    out += struct.pack('>I', 0)
    assert len(out) == size
    return out + name.encode('latin-1') + b'\0'


def main():
    body = b'AHIM' + chunk(b'AUDN', b'btaudio\0')
    for aid, name, stereo, pan in MODES:
        body += chunk(b'AUDM', audm(aid, name, stereo, pan))
    data = b'FORM' + struct.pack('>I', len(body)) + body
    open(sys.argv[1], 'wb').write(data)


if __name__ == '__main__':
    main()
