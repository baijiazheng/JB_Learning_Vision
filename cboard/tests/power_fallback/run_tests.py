#!/usr/bin/env python3
from pathlib import Path
import os, subprocess, tempfile, xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[2]
proj=root/'MDK-ARM'/'DevC.uvprojx'
c=ET.parse(proj).getroot().find('.//Targets/Target/TargetOption/TargetArmAds/Cads/VariousControls')
inc=[(proj.parent/p.replace('\\','/')).resolve() for p in c.findtext('IncludePath').split(';') if p]
args=[os.environ.get('CLANG','clang'),'-std=gnu99','-fms-extensions','-D__packed=__attribute__((packed))','-Wno-int-to-pointer-cast','-Wno-pointer-to-int-cast','-Wno-unknown-attributes','-Wno-address-of-packed-member','-ffunction-sections','-fdata-sections','-fsanitize=address,undefined','-g','-Wl,--gc-sections']
args += ['-D'+d for d in c.findtext('Define').split(',')] + ['-I'+str(p) for p in inc]
with tempfile.TemporaryDirectory() as d:
    out=str(Path(d)/'test_power')
    subprocess.run(args+[str(root/'tests/power_fallback/test_power.c'),str(root/'User/device/referee.c'),str(root/'User/module/chassis.c'),str(root/'User/module/cap.c'),str(root/'User/component/limiter.c'),str(root/'User/component/capacity.c'),'-lm','-o',out],check=True)
    subprocess.run([out],check=True)
