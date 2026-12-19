#!/usr/bin/env python3
from pathlib import Path
import os,subprocess,tempfile,xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[2]
proj=root/'MDK-ARM'/'DevC.uvprojx'
c=ET.parse(proj).getroot().find('.//Targets/Target/TargetOption/TargetArmAds/Cads/VariousControls')
inc=[(proj.parent/p.replace('\\','/')).resolve() for p in c.findtext('IncludePath').split(';') if p]
args=[os.environ.get('CLANG','clang'),'-std=gnu99','-fms-extensions','-D__packed=__attribute__((packed))','-Wno-int-to-pointer-cast','-Wno-pointer-to-int-cast','-Wno-unknown-attributes','-Wno-address-of-packed-member','-ffunction-sections','-fdata-sections','-fsanitize=address,undefined','-fno-sanitize-recover=all','-g','-Wl,--gc-sections']
args += ['-D'+d for d in c.findtext('Define').split(',')] + ['-I'+str(p) for p in inc]
args += ['-include',str(root/'tests/ports_2027/host_irq.h')]
files=['tests/ports_2027/test_ports.c','User/bsp/c/console.c','User/bsp/c/usb.c','USB_DEVICE/App/usbd_cdc_if.c','User/device/ai.c','User/component/crc16.c']
with tempfile.TemporaryDirectory() as d:
    out=str(Path(d)/'test_ports')
    subprocess.run(args+[str(root/f) for f in files]+['-o',out],check=True)
    subprocess.run([out],check=True)
