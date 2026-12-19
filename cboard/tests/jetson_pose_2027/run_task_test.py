from pathlib import Path
import os, subprocess, tempfile, xml.etree.ElementTree as ET
root = Path(__file__).resolve().parents[2]
proj = root / 'MDK-ARM/DevC.uvprojx'
c = ET.parse(proj).getroot().find('.//Targets/Target/TargetOption/TargetArmAds/Cads/VariousControls')
inc = [(proj.parent / p.replace('\\', '/')).resolve() for p in c.findtext('IncludePath').split(';') if p]
args = [os.environ.get('CLANG', 'clang'), '-std=gnu99', '-fms-extensions', '-D__packed=__attribute__((packed))', '-Wno-int-to-pointer-cast', '-Wno-pointer-to-int-cast', '-Wno-unknown-attributes', '-Wno-address-of-packed-member', '-ffunction-sections', '-fdata-sections', '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-Wl,--gc-sections']
args += ['-D'+d for d in c.findtext('Define').split(',')] + ['-I'+str(p) for p in inc]
with tempfile.TemporaryDirectory() as d:
    out = str(Path(d)/'test_task')
    subprocess.run(args + [str(root/'tests/jetson_pose_2027/test_task.c'), str(root/'User/task/ai.c'), '-o', out], check=True)
    subprocess.run([out], check=True)
