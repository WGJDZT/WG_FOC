"""Rebuild and verify R5 source against user's unmodified WG_FOC and the Artery SDK."""
from build import H,run,build,hashlib,Path,argparse,sp,json
import sys, os
def rev(p):
 try:return run(['git','-C',p,'rev-parse','HEAD'])
 except (OSError,sp.CalledProcessError):return 'unknown'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 if not __debug__:raise RuntimeError('Do not disable assertions')
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('--out',type=Path,default=H/'build')
 ap.add_argument('--sdk',type=Path,required=True)
 ap.add_argument('--repo',type=Path,required=True)
 ap.add_argument('--gcc',default='gcc')
 a=ap.parse_args();a.out=a.out.resolve();a.out.mkdir(parents=True,exist_ok=True)
 rep={'WG_FOC':rev(a.repo),'Artery':rev(a.sdk),'native_gcc':run([a.gcc,'-dumpfullversion']),'host':[],'ARM':[]}
 for hz in [144,288]:
  for j in [False,True]:
   f=build(a.sdk,a.out,hz,j,a.repo if hz==144 and not j else None)
   data=json.loads(f.with_suffix('.json').read_text('utf8'))
   rep['ARM'].append(data)
 rep['RS485']=[]
 for hz in [144,288]:
  for opt in [1,2]:
   f=build(a.sdk,a.out,hz,bus=opt)
   rep['RS485'].append(json.loads(f.with_suffix('.json').read_text('utf8')))
 for fl in (0,1):
  exe=a.out/('unit'+str(fl)+('.exe' if os.name=='nt' else ''))
  cmd=[a.gcc,'-std=c11','-O2','-Wall','-Wextra','-Werror','-I',H,'-I',H.parent,'-I',a.repo,
       '-DFOC_USE_FLOAT='+str(fl),H/'tools/host.c',H/'hal_readout.c',a.repo/'core/transform.c','-o',exe,'-lm']
  sp.run(cmd,check=True)
  msg=run([str(exe)]);assert msg==('float PASS' if fl else 'fixed PASS')
  print(msg);rep['host'].append(msg)
 sp.run([sys.executable,'-B',H/'tools/arm_model.py',a.out],check=True)
 sp.run([sys.executable,'-B',H/'tools/test_bus.py',a.out],check=True)
 rep['rs485_report_sha256']=sha(a.out/'RS485_model.json')
 rep['serial_offline']=run([sys.executable,'-B',H/'query.py','--test']).splitlines()
 assert rep['serial_offline'][0].startswith('PASS')
 rep['host_coverage']={'adc_codes':4096,'stale_sequences':65536,'new_sequences':65535,
     'valid_sample_masks_per_axis':8,'axes':2,'ADC_hal':True,'Clarke_from_user_repo':True}
 rep['wg_foc_sha256']={n:sha(a.repo/n) for n in ['hal/hal_adc.h','core/types.h','core/transform.c','core/transform.h','foc_config.h']}
 files=[H/'bench.c',H/'buscheck.h',H/'bench.ld',H/'at32f435_437_conf.h',H/'link.h',H/'snapshot.h',H/'hal_readout.c',
        H/'hal_readout.h',H.parent/'wg_r5_pins.h',H.parent/'wg_r5_ntc.h',H/'build.py',H/'verify.py',
        H/'tools/host.c',H/'tools/arm_model.py',H/'tools/test_bus.py',H/'query.py']
 rep['source_sha256']={k.relative_to(H.parent).as_posix():sha(k) for k in files}
 rep['arm_report_sha256']=sha(a.out/'ARM_model.json')
 rep['limit']='SW only. No flashing, power, measured timings or real motor control.'
 (a.out/'Build.json').write_text(json.dumps(rep,indent=2)+'\n','utf8')
if __name__=='__main__':main()
