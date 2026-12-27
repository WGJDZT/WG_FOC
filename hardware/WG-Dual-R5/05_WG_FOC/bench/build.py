"""Cross-compile locally. No programmer or debug probe is opened."""
from pathlib import Path
import json,hashlib,subprocess as sp,argparse,shutil
H=Path(__file__).resolve().parent
def run(cmd):
 return sp.check_output([str(s) for s in cmd],text=True,encoding='utf8',errors='replace').strip()
def build(sdk,out,mhz,fixture=False,repo=None,bus=0):
 if bus not in (0,1,2) or (fixture and bus):raise ValueError("only one assembly or fixture mode")
 out=out.resolve(); out.mkdir(exist_ok=True,parents=True)
 tool='arm-none-eabi-';gcc=tool+'gcc';lib=sdk.resolve()/'libraries'
 cmsis=lib/'cmsis/cm4';dr=lib/'drivers'
 name=f'R5_{mhz}_'+('Jumpers' if fixture else ['Passive','CDCTL','Bypass'][bus])
 arm=['-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-std=gnu11','-Os','-g','-ffreestanding','-fno-common','-ffunction-sections','-fdata-sections','-fno-strict-aliasing','-fno-unwind-tables','-fno-asynchronous-unwind-tables','-Wall','-Wextra','-Werror','-DAT32F435RGT7',f'-DWG_MHZ={mhz}',f'-DWG_SPI_FIXTURE={int(fixture)}',f'-DWG_BUS_CHECK={bus}']
 for p,d in [(Path.cwd(),'build'),(H,'bench'),(sdk.resolve(),'AT32'),(H.parent,'R5')]:arm+=['-ffile-prefix-map='+p.as_posix()+'='+d,'-ffile-prefix-map='+str(p)+'='+d]
 for path in [H,H.parent,cmsis/'core_support',cmsis/'device_support',dr/'inc']:arm.append('-I'+str(path))
 src=[H/'bench.c',cmsis/'device_support/system_at32f435_437.c']+[dr/'src'/f'at32f435_437_{m}.c' for m in ['adc','crm','flash','pwc','can','usart','spi']]
 cmd=[gcc,*arm,*src,'-T',H/'bench.ld','-nostartfiles','-Wl,--gc-sections','-Wl,--build-id=none','-Wl,-Map='+str(out/(name+'.map')),'-o',out/(name+'.elf'),'-lc','-lgcc']
 sp.run(cmd,check=True)
 if repo:
  for fl in (0,1):
   sp.run([gcc,*arm,'-I'+str(repo.resolve()),'-DFOC_USE_FLOAT='+str(fl),'-c',H/'hal_readout.c','-o',out/f'hal_readout_{fl}.o'],check=True)
 elf=out/(name+'.elf')
 syms=run([tool+'nm',elf])
 assert not any(t in syms for t in ['can_message_transmit','can_transmit_cancel','tmr_output','tmr_channel','flash_word_program','flash_sector_erase'])
 data={'name':name,'compiler':run([gcc,'-dumpfullversion']),'size':list(map(int,run([tool+'size',elf]).splitlines()[1].split()[:3]))}
 for fmt,sfx in [('ihex','hex'),('binary','bin')]:
  f=out/(name+'.'+sfx)
  sp.run([tool+'objcopy','-O',fmt,elf,f],check=True)
  data[sfx]=hashlib.sha256(f.read_bytes()).hexdigest()
 (out/(name+'.json')).write_text(json.dumps(data,indent=2)+'\n','utf8')
 print(data)
 return elf
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('--sdk',type=Path,required=True)
 ap.add_argument('--out',type=Path,default=H/'build')
 ap.add_argument('--repo',type=Path)
 ap.add_argument('--mhz',type=int,choices=(144,288),default=144)
 m=ap.add_mutually_exclusive_group()
 m.add_argument('--cdctl',action='store_true',help='isolated RS-485 test, U6 fitted, R80..82 open')
 m.add_argument('--bypass',action='store_true',help='modified assembly ONLY, U6 removed, R80..82 fitted')
 m.add_argument('--jumpers',action='store_true',help='SPI fixture only, all encoder cables MUST be disconnected')
 a=ap.parse_args()
 build(a.sdk,a.out,a.mhz,a.jumpers,a.repo,1 if a.cdctl else 2 if a.bypass else 0)

