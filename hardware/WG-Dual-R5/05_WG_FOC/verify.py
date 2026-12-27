"""Run from anywhere. python verify.py /path/to/WG_FOC [--host-only]"""
from pathlib import Path
import subprocess as sp, tempfile, argparse, sys, re
here=Path(__file__).resolve().parent
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('repo',type=Path)
p.add_argument('--host-only',action='store_true')
p.add_argument('--csv',type=Path,help='Optional host RK4 simulation output')
p.add_argument('--sensorless',type=Path,help='Optional sensorless CSV, also pass --csv')
o=p.parse_args();r=o.repo.resolve()
if o.sensorless and not o.csv:p.error('--sensorless requires --csv')
cmake=(r/'CMakeLists.txt').read_text(encoding='utf-8-sig')
def sources(key):
    block=cmake.split('set('+key,1)[1].split(')',1)[0]
    return [str(r/z) for z in re.findall(r'[\w./-]+\.c\b',block)]
files=sources('WG_FOC_SOURCES')+sources('WG_FOC_CTRL_PATH_SOURCES')
assert any(k.endswith('dual_motor.c')for k in files)
common=['-std=c99','-O2','-I',str(r),'-I',str(here),'-DFOC_USE_FLOAT=1','-DFOC_CTRL_PATH=1','-DFOC_ENABLE_FLUX_OBS=1','-DFOC_ENABLE_SMO=1','-ffunction-sections','-fdata-sections']
warn=['-Wall','-Wextra','-Werror']
def call(cmd):
    sp.run(cmd,cwd=tmp,check=True)
def version(name):
    print(sp.check_output([name,'--version'],text=True).splitlines()[0],flush=True)
with tempfile.TemporaryDirectory(prefix='wg_r5_') as tmp:
    print('WG_FOC sources',len(files),'CASCADE_PID, FOC_USE_FLOAT=1, FOC_ENABLE_FLUX_OBS=1, FOC_ENABLE_SMO=1',flush=True)
    version('gcc')
    local=[str(here/x)for x in ['wg_r5.c','test_wg_r5.c']]
    call(['gcc',*common,*warn,'-fsyntax-only',*local])
    call(['gcc',*common,*files,*local,'-o','test.exe','-lm'])
    call([str(Path(tmp,'test.exe'))])
    drive=str(here/'test_drive.c')
    call(['gcc',*common,*warn,'-fsyntax-only',drive])
    call(['gcc',*common,*files,str(r/'tests/sim_pmsm.c'),local[0],drive,'-o','plant.exe','-lm'])
    call([str(Path(tmp,'plant.exe'))]+[str(f.resolve())for f in [o.csv,o.sensorless] if f])
    if o.host_only:sys.exit()
    arm='arm-none-eabi-'
    version(arm+'gcc')
    cpu=['-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard']
    call([arm+'gcc',*common,*cpu,*warn,'-c',local[0]])
    call([arm+'gcc',*common,*cpu,'-c',*files])
    objs=[str(x) for x in Path(tmp).glob('*.o')]
    assert len(objs)==len(files)+1
    call([arm+'gcc',*cpu,'-r','-nostdlib',*objs,'-o','core_with_adapter.o'])
    call([arm+'size','wg_r5.o','core_with_adapter.o'])
    meta=sp.check_output([arm+'readelf','-A','wg_r5.o'],cwd=tmp,text=True)
    print('\n'.join(t for t in meta.splitlines() if 'FP_' in t or 'VFP' in t or 'CPU_name' in t))
    assert 'Tag_ABI_VFP_args' in meta
    undefined=sp.check_output([arm+'nm','-u','core_with_adapter.o'],cwd=tmp,text=True)
    assert not any(re.search(r'\b(foc_|wg_r5_)',q) for q in undefined.splitlines()),undefined
    print('PASS  Cortex-M4F hard-float relocatable link. No startup code or target binary.')

