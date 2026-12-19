#!/usr/bin/env python3
"""Host-only syntax check of the project-defined includes and defines, not a link."""
from pathlib import Path
import os, subprocess, sys, xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[2]
proj=root/'MDK-ARM'/'DevC.uvprojx'
files=['User/device/referee.c','User/task/referee.c','User/module/chassis.c','User/module/cap.c','User/module/gimbal.c','User/module/config.c','User/task/ctrl_shoot.c','Core/Src/usart.c','User/module/shoot.c','User/task/cap.c','User/task/init.c','User/task/ctrl_chassis.c','User/device/ai.c','User/device/can.c','User/component/cmd.c','User/component/ui.c','User/task/command.c','User/task/user_task.c','User/bsp/c/uart.c','Core/Src/stm32f4xx_it.c','User/bsp/c/console.c','User/bsp/c/usb.c','User/task/cli.c','User/task/ai.c','USB_DEVICE/App/usbd_cdc_if.c','USB_DEVICE/App/usbd_desc.c','USB_DEVICE/Target/usbd_conf.c','User/component/FreeRTOS_CLI.c']
failed=False
for t in ET.parse(proj).getroot().findall('.//Targets/Target'):
    c=t.find('./TargetOption/TargetArmAds/Cads/VariousControls')
    defs=c.findtext('Define').split(',')
    inc=[(proj.parent / p.replace('\\','/')).resolve() for p in c.findtext('IncludePath').split(';') if p]
    args=[os.environ.get('CLANG','clang'),'-std=gnu99','-fsyntax-only','-fms-extensions','-D__packed=__attribute__((packed))','-Wno-int-to-pointer-cast','-Wno-pointer-to-int-cast','-Wno-unknown-attributes','-Wno-address-of-packed-member']
    args += ['-D'+d for d in defs] + ['-I'+str(p) for p in inc]
    print('Target:',t.findtext('TargetName'),'; host clang syntax only',flush=True)
    for f in files:
        cp=subprocess.run(args+[str(root/f)],capture_output=True,text=True)
        if cp.returncode:
            print('FAIL',f,'\n',cp.stderr);failed=True
        else:
            print('PASS',f)
            if cp.stderr.strip(): print(cp.stderr.strip())
if failed: sys.exit(1)
