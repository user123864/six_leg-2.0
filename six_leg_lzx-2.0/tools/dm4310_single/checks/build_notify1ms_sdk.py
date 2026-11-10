#!/usr/bin/env python3
"""Reproducible experiment on one exact SDK build; original remains untouched."""
import hashlib
import json
from pathlib import Path
import struct

HERE=Path(__file__).resolve().parents[1]
EXPECTED='bec4ca4421f5366c90fa11cc34f2f683ed71a6372e15c265e7e4b17e720607dd'

def main():
    source=HERE/'sdk/linux_x86_64/libdm_device.so'
    original=source.read_bytes()
    if hashlib.sha256(original).hexdigest()!=EXPECTED:
        raise RuntimeError('SDK hash differs from inspected build; refusing patch')
    if original[0x10318:0x10320]!=bytes.fromhex('660f6f05c04e0000'):
        raise RuntimeError('notification function instruction differs')
    if original[0x151e0:0x151f0]!=struct.pack('<qq',0,100_000_000):
        raise RuntimeError('timespec differs')
    modified=bytearray(original)
    modified[0x151e8:0x151f0]=struct.pack('<q',1_000_000)
    changed=[i for i,(a,b) in enumerate(zip(original,modified)) if a!=b]
    if changed!=list(range(0x151e8,0x151ec)):
        raise RuntimeError('unexpected byte modifications')
    target=HERE/'sdk/experimental/linux_x86_64/libdm_device_notify1ms.so'
    target.parent.mkdir(parents=True,exist_ok=True)
    if target.exists() and target.read_bytes()!=modified:
        raise RuntimeError('existing experiment differs; refusing overwrite')
    target.write_bytes(modified)
    manifest={'source':str(source.relative_to(HERE)), 'source_sha256':EXPECTED,
              'experimental':str(target.relative_to(HERE)),
              'experimental_sha256':hashlib.sha256(modified).hexdigest(),
              'patch_file_offset':'0x151e8','old_idle_sleep_ns':100_000_000,
              'new_idle_sleep_ns':1_000_000,'changed_byte_count':4,
              'status':'local experiment, not an official vendor release',
              'scope':'notification_thread_func idle sleep only; no firmware or default SDK replacement'}
    target.with_suffix('.manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(manifest,indent=2))

if __name__=='__main__':main()
