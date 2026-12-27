"""Concrete Cortex-M4 instruction smoke tests. Deterministic register stimuli.
Not a timing, APB electrical or analog model. No probe, USB or bus access."""
import sys,json,hashlib,struct,collections,argparse
from pathlib import Path
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_PC,UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_XPSR,UC_CPU_ARM_CORTEX_M4
from elftools.elf.elffile import ELFFile
P=0x40000000;A=0x40020000;B=A+0x400;C=A+0x800;H=A+0x1c00;CRM=A+0x3800
ADC=0x40012000;USART=0x40011400;CAN=0x40006800;S1=0x40013000;S3=0x40003c00
ROM=0x08000000;RAM=0x20000000
SIGNALS={A:0x700,B:0x1c0,C:0x310,H:0}
VEC=ROM+0x1fc
class Model:
 def __init__(self,elf,rev=1,fail='',debug=False):
  self.debug=debug;self.fail=fail
  self.file=elf;self.mhz=int(elf.stem.split('_')[1]);self.fixture='Jumpers' in elf.name
  self.samples={0:2055,1:2013,2:2056,3:2123,4:2093,5:2016,10:1011,11:1055,12:1897,13:2100,6:2001}
  self.adc_order=[];self.preempt=[];self.tx=bytearray();self.edges=[];self.portlog=[];self.spi=collections.defaultdict(list)
  self.reg=collections.defaultdict(int,{CRM:3, CRM+0x74:1<<27, USART:0xc0,S1+8:2,S3+8:2,C+0x10:0,
    A:0xa8000000,B:0x280,A+12:0x64000000,B+12:0x100, CAN:0x10002,CAN+4:2})
  self.uc=u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
  u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
  for x,l in ((ROM,0x20000),(RAM,0x10000),(0x1ffff000,4096),(0xe0000000,0x100000)):
   u.mem_map(x,l)
  u.mmio_map(P,0x30000,self.read,None,self.write,None)
  u.mem_write(0x1ffff7f1,bytes([rev<<4]))
  with elf.open('rb') as fd:
   tab=ELFFile(fd);self.syms={s.name:s['st_value'] for s in tab.get_section_by_name('.symtab').iter_symbols() if s.name}
   for s in tab.iter_segments():
    if s['p_type']=='PT_LOAD' and s['p_filesz']:
     u.mem_write(s['p_paddr'],s.data())
  self.start=self.syms['Reset_Handler']&~1
  self.after=self.start+bytes(u.mem_read(self.start,180)).index(b'\x62\xb6')+2
  assert self.r32(ROM)==RAM+65536 and self.r32(ROM+4)==self.start+1
  assert self.r32(ROM+60)==self.syms['SysTick_Handler']
  assert self.r32(ROM+4*82)==self.syms['CAN2_SE_IRQHandler']
  u.reg_write(UC_ARM_REG_XPSR,0x01000000)
  u.reg_write(UC_ARM_REG_SP,RAM+65536)
  self.trap=False
  def check(uc,addr,sz,data):
   self.trap=True
  tp=self.syms['Trap']&~1
  u.hook_add(UC_HOOK_CODE,check,begin=tp,end=tp)
  self.run(self.start,self.after,3200000,bad=fail in ('osc','pll'))
  if fail not in ('osc','pll'):
   self.saved=u.context_save()
   if debug:print('START',self.report(),{hex(k):hex(v)for k,v in self.reg.items() if v})
 def r32(self,addr):return int.from_bytes(self.uc.mem_read(addr,4),'little')
 def report(self):return list(struct.unpack('<31I',self.uc.mem_read(self.syms['report'],4*31)))
 def run(self,start,end,maxins,bad=False):
  try:self.uc.emu_start(start|1,end,count=maxins)
  except Exception:
   print(hex(self.uc.reg_read(UC_ARM_REG_PC)),self.report());raise
  at=self.uc.reg_read(UC_ARM_REG_PC)
  assert (bad and self.trap) or (not bad and not self.trap and at==end),(self.file.name,self.fail,hex(at),hex(end),self.report())
 def call(self,fn='SysTick_Handler'):
  self.uc.context_restore(self.saved)
  self.uc.reg_write(UC_ARM_REG_LR,VEC|1)
  self.run(self.syms[fn],VEC,2300000)
  return self.report()
 def read(self,u,off,size,ctx):
  a=P+off; v=self.reg[a]
  if a in (S1+12,S3+12):self.reg[a-4]&=~1
  if a==ADC+0x4c:self.reg[ADC]&=~2
  return v & ((1<<(size*8))-1)
 def write(self,u,off,size,v,ctx):
  a=P+off; r=self.reg;old=r[a]
  if self.debug and a>=CRM and a<CRM+0x80:print(hex(a),hex(v))
  if a==CRM:
   if v&65536 and self.fail!='osc':v |= 1<<17
   if v&1<<24 and self.fail!='pll':v |= 1<<25
  elif a==CRM+8:v=(v&~12)|((v&3)<<2)
  elif a==CRM+0x74 and v&1<<24:v&=0x00ffffff
  elif a==CAN:r[CAN+4]=(r[CAN+4]&~3)|(v&3)
  elif a==CAN+12 and v&32:v=0
  elif a==CRM+0x20 and v&(1<<26):
   for k in list(r):
    if CAN<=k<CAN+0x400:r[k]=0
  elif CAN+0x180<=a<CAN+0x1b0:raise AssertionError('CAN transmit mailbox touched')
  elif a==USART+4:self.tx.append(v&255)
  elif a in (S1+12,S3+12):
   self.spi[a-12].append(v)
   r[a-4]=3
   if self.fail=='wire' and a==S3+12:v ^= 1
  elif ADC<=a<ADC+0x300:
   base=a&~255
   if a==base:v=old&v
   if a-base==8:
    if v&1 and self.fail!='ready':r[base]|=64
    v &= ~12
    if v&(1<<22):
     assert base==ADC and (r[ADC+0x304]&31)==0x15
     pair=[]
     for p in (ADC,ADC+0x100,ADC+0x200):
      psq=r[p+0x38]
      assert psq>>20==1
      channels=[(psq>>k)&31 for k in (10,15)]
      pair.append(channels)
      for j,n in enumerate(channels):
       assert ((r[p+16]>>(3*n))&7)==4
       r[p+0x3c+j*4]=self.samples[n]
      if self.fail!='sync' or p==ADC:r[p]|=4
     self.preempt.append(pair);v&=~(1<<22)
    if v&(1<<30):
     assert base==ADC
     n=r[base+0x34]&31
     assert ((r[base+(12 if n>=10 else 16)]>>(3*(n%10)))&7)==7
     self.adc_order.append(n)
     r[base+0x4c]=self.samples[n];r[base]|=2
     if self.fail=='overrun':r[base]|=32
     v&=~(1<<30)
  elif A<=a<A+0x2000:
   port=a&~1023; offset=a-port
   if port in SIGNALS:
    stop=SIGNALS[port];hi=r[port+20]
    if offset==24:hi=(hi|(v&65535))&~(v>>16)
    if offset==40:hi&=~v
    if offset==20:hi=v
    if offset in (20,24,40):
     assert not hi&stop,('unsafe output',hex(port),hex(hi))
     if port==A and (hi^r[A+20])&(1<<15):self.edges.append(1 if hi&(1<<15) else 0)
     r[port+20]=hi
     self.portlog.append([port,offset,v])
    if offset==0:
     for pin in range(16):
      if stop>>pin&1:assert ((v>>(2*pin))&3)!=2,('PWM enabled',pin)
  r[a]=v
 def send(self,op=1,e=1,q=0,dlc=8,rtr=False,ext=False):
  r=self.reg;r[CAN+12]=1;r[CAN+0x1b0]=(0x5a5<<(3 if ext else 21))|(rtr<<1)|(ext<<2)
  r[CAN+0x1b4]=dlc;r[CAN+0x1b8]=0x3552|(op<<16)|((op^255)<<24);r[CAN+0x1bc]=e|(q<<16)
  return self.call()
 def serial(self):
  self.uc.context_restore(self.saved)
  self.uc.mem_write(self.syms['report'],struct.pack('<I',251))
  self.uc.emu_start(self.after|1,VEC,count=45000)
  return self.tx.decode().strip()
 def mode(self,p,n):return (self.reg[p]>>(n*2))&3
 def af(self,p,n):return (self.reg[p+32+4*(n//8)]>>(n%8*4))&15


def audit(elf):
 m=Model(elf)
 r=m.reg
 boot=m.report()
 assert boot[2:5]==[0,1,m.mhz*1000000],boot
 assert m.portlog[:4]==[[C,40,0x110],[C,40,0x200],[B,40,0x1c0],[A,40,0x700]]
 assert m.r32(0xe000e014)==m.mhz*1000-1
 assert r[CRM+4]==(0x422402 if m.mhz==288 else 0x432402)
 assert r[CRM+8]&0xfcff==0x900a
 assert r[CRM+0x30]&0x87==0x87 and r[CRM+0x44]&0x720==0x720
 assert r[CRM+0x40]&(1<<26)
 for p,n,af in [(A,11,8),(B,12,9)]:
  assert m.mode(p,n)==2 and m.af(p,n)==af
 for p,n in [(A,15),(B,1),(B,2),(B,13),(A,8),(A,9),(A,10),(B,6),(B,7),(B,8),(C,4),(C,8),(C,9)]:
  assert m.mode(p,n)==1,(hex(p),n,m.mode(p,n))
 for p,n in [(C,7),(C,14),(C,5)]:assert m.mode(p,n)==0 and not ((r[p+12]>>(n*2))&3)
 assert r[B+20]&(1<<13) and not r[B+20]&(1<<15)
 assert m.mode(B,11)==m.mode(B,10)==0
 for p,n in [(A,n)for n in range(7)]+[(C,n)for n in range(4)]:
  assert m.mode(p,n)==3
 assert r[ADC+0x304]&0xf001f==(0x20015 if m.mhz==288 else 0x15)
 assert r[USART+8]==m.mhz*500000//115200
 assert r[CAN+28]==(0x811c0011 if m.mhz==288 else 0x811c0008)
 assert r[CAN]&0x51==0x10 and r[CAN+0x21c]&1 and r[CAN+0x20c]&1 and r[CAN+0x204]&1
 assert r[CAN+0x240]==r[CAN+0x244]==0x5a5<<21
 for p,n,af in [(B,3,5),(B,4,5),(B,5,5),(C,10,6),(C,11,6),(C,12,6)]:
  assert m.mode(p,n)==2 and m.af(p,n)==af if m.fixture else m.mode(p,n)==0
 assert m.mode(B,9)==m.mode(H,2)==int(m.fixture)
 if m.fixture:
  for p in [S1,S3]:
   div=2<<((r[p]>>3)&7)
   assert r[p]&0xffc7==0x344 and m.mhz*500000//div==562500
 r[B+16]=1<<4|1<<9;r[H+16]=1<<2;r[C+16]=1<<10
 z=m.call()
 assert m.edges==[1,0] and z[:5]==[1,1,0,1,m.mhz*1000000]
 assert z[5:19]==[2056,2013,2055,2016,2093,2123,1011,1055,1897,2100,2001,15,0,0]
 assert z[27:29]==([0,0] if m.fixture else [5,3])
 assert m.preempt==[[[2,5],[1,4],[0,3]]] and m.adc_order==[10,11,12,13,6]
 assert not r[B+20]&4
 assert m.send()[24]==0 and m.send(2,1,1)[24:27]==[1,1,1]
 for i in range(29):assert m.call()[24]==1
 assert m.call()[24]==0
 assert m.send(2,1,2)[24]==0 and m.send(1,1,0)[24]==0
 assert m.send(1,2,0)[24]==0 and m.send(2,2,1)[24]==1
 assert m.send(2,2,1)[24]==0
 assert not m.send(2,2,2)[24]
 for e,kw in enumerate([{'dlc':7},{'dlc':9},{'rtr':True},{'ext':True}],3):
  m.send(1,e,0)
  assert not m.send(2,e,1,**kw)[24]
 m.send(1,7,0);m.send(2,7,1)
 assert not m.send(3,7,2)[24] and not m.send(2,7,2)[24]
 m.send(1,8);m.send(2,8,1)
 ms=m.report()[0]
 for i in range(ms,251):m.call()
 assert m.edges==[1,0]*251 and r[B+20]&2
 if m.fixture:
  assert m.report()[17]==3
  assert m.spi[S1]==m.spi[S3]==[150,105,0,255]*2
 else:assert not m.spi
 wire=m.serial()
 assert wire.startswith('R5,') and len(wire.split(','))==31
 fields=list(map(int,wire[3:].split(',')))
 assert fields[4:14]==[0,0,2056,2013,2055,2016,2093,2123,1897,23995],fields
 assert fields[1:4]==[1,251,251]
 # Primary model above uses mask B. Exercise mask A independently.
 t=Model(elf,0)
 assert t.report()[3]==0
 t.samples[10]=4095;t.samples[11]=0
 assert t.call()[16]==3
 t.samples[6]=4095
 assert t.call()[16]==1 and t.reg[B+20]&4
 t.reg[C+16]=0x4080
 z=t.call();assert z[2]==64 and z[18]==3 and t.reg[B+20]&4
 t.reg[C+16]=0
 assert t.call()[2]==64
 failures=[]
 for err in ('sync','overrun','ready','osc','pll')+(('wire',) if m.fixture else ()):
  t=Model(elf,fail=err)
  if err=='wire':t.uc.mem_write(t.syms['report'],struct.pack('<I',99))
  if err in ('osc','pll'):
   assert t.trap and t.report()[2]&16
  else:
   z=t.call(); assert z[2]==(2 if err=='wire' else 1)
   if err!='wire':assert z[1]==0
  assert t.reg[B+20]&4
  failures.append(err)
 for err in (0x10,2,4,0x80):
  t=Model(elf,0)
  t.send(1,1);assert t.send(2,1,1)[24]==1
  if err==0x80:t.reg[CAN+12]|=16
  else:t.reg[CAN+24]=err
  if err==0x10:t.call('CAN2_SE_IRQHandler')
  z=t.call()
  assert not z[24] and z[2]==4 and z[22]==(0 if err==0x80 else err)
  t.send(1,2);assert t.send(2,2,1)[24]==0
  failures.append({0x10:'stuff',2:'passive',4:'bus_off',128:'FIFO_full_overrun'}[err])
 return dict(image=elf.stem,bin_sha256=hashlib.sha256(elf.with_suffix('.bin').read_bytes()).hexdigest(),passed=True,
  oscillator_MHz=16,cpu_MHz=m.mhz,passive=not m.fixture,mask_codes=[0,1],adc_clk_MHz=72,
  raw_UVW=z[5:11],aux_order=m.adc_order[:5],preempt_rank=m.preempt[0],scopes=len(m.edges)//2,uart=wire,
  bit_timing_hex=hex(r[CAN+28]),CAN_bits_per_s=500000,sample_point=0.875,TX_mailbox_writes=0,
  stream_timeout_ms=30,probing=['late','repeat','old_hello','new_hello','stop','short','long','extended','remote'],
  injected=failures+['open_motor_A','short_motor_B','board_NTC_range','CLR_high'],
  dangerous_gpio_sets=0,pwm_af_selections=0)
def main():
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('out',type=Path)
 args=ap.parse_args()
 images=sorted(f for f in args.out.glob('R5_*.elf') if f.stem.endswith(('Passive','Jumpers')))
 assert len(images)==4
 results=[]
 for f in images:
  results.append(audit(f))
  print(f.name,'passed')
 (args.out/'ARM_model.json').write_text(json.dumps({'limits':'Instruction-level model, scripted register readbacks. No physical clock, interrupt latency, signal, thermal or drive qualification.','images':results},indent=2)+'\n','utf8')
if __name__=='__main__':main()

