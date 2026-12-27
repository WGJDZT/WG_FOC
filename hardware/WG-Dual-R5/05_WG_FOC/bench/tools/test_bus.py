"""Instruction tests for the two R5 assembly options. No physical port access."""
from arm_model import Model,struct,sys,json,Path,P,B,C,CRM,hashlib
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from query import ask,wire,decode,usbline,crc
S2=P+0x3800;U3=P+0x4800
class Board(Model):
 def __init__(self,path,**kw):
  self.cdb='CDCTL' in path.name
  self.cs=False;self.bits=[];self.frames=[];self.ctrl={0:0x10,0x36:1,2:0x10,0x10:0x21}
  self.rx=bytearray();self.sendbuf=bytearray();self.response=bytearray();self.txde=[]
  self.rxflags=0;self.irq_mask=False;self.echo='';self.no_spi=False
  super().__init__(path,**kw)
  self.reg[U3]=0xc0;self.reg[S2+8]=2;self.reg[C+16]|=1<<5
  for port,offset,v in self.portlog:
   if port==B and offset==24:assert not v&0x8000
  assert self.mode(B,11)==(1 if self.cdb else 2)
  assert self.mode(B,10)==2 and self.af(B,10)==(5 if self.cdb else 7)
  if self.cdb:
   assert self.reg[B+20]&(1<<11)
   assert all(self.mode(B,x)==2 and self.af(B,x)==5 for x in [14,15])
   assert self.mhz*500000//(2<<((self.reg[S2]>>3)&7))==562500 and self.reg[S2]&0xffc7==0x344
   assert self.reg[CRM+0x40]&(1<<14)
  else:
   assert self.mode(B,15)==1 and self.af(B,11)==7 and not self.reg[B+20]&(1<<15)
   assert self.reg[U3+8]==self.mhz*500000//115200 and self.reg[CRM+0x40]&(1<<18)
  self.call()
 def bus(self):return list(struct.unpack('<8I',self.uc.mem_read(self.syms['bus'],32)))
 def poll(self,ms):
  self.uc.mem_write(self.syms['report'],struct.pack('<I',ms&0xffffffff))
  self.call('bus_poll')
  assert not self.cs
  return self.bus()
 def read(self,u,off,sz,ctx):
  a=P+off
  if a==S2+12:self.reg[S2+8]&=~1
  if a==U3+4:self.reg[U3]&=~0x2f
  return super().read(u,off,sz,ctx)
 def write(self,u,off,sz,v,ctx):
  a=P+off
  if a==B+40 and v&(1<<11):
   assert self.cdb and not self.cs
   self.cs=True;self.bits=[]
  if a==B+24 and v&(1<<11):
   assert self.cdb
   if self.cs:
    self.cs=False
    if self.bits:self.frames.append(bytes(self.bits))
  if a==S2+12:
   assert self.cs and self.cdb and self.reg[S2+8]&3==2
   self.bits.append(v)
   op=self.bits[0]
   if len(self.bits)>1:
    n=op&127
    if op&128:
     if n==0x15:self.sendbuf.append(v)
     elif n==1 and v==128:self.ctrl.update({1:0,2:16,16:0x21,17:0})
     elif n==0x16:
      assert v in [3,17]
      self.reg[C+16]|=1<<5;self.ctrl[16]&=~2;self.rx.clear()
     elif n==0x17:
      if v==3:
       assert self.sendbuf
       self.response+=wire(self.sendbuf)
      else:assert v==17
      self.sendbuf.clear()
     else:self.ctrl[n]=v
     v=0
    elif n==0x14:
     assert self.rx
     v=self.rx.pop(0)
    else:v=self.ctrl.get(n,0)
   self.reg[S2+8]=2 if self.no_spi else 3
  if a==U3+4:
   assert not self.cdb and self.reg[B+20]&0x8000
   self.response.append(v&255)
   self.reg[U3]=0xc0 if self.echo=='timeout' else 0xe0
   if self.echo=='mismatch':v^=1
  if a==B+24 and v&0x8000:
   assert not self.cdb
   self.txde.append(1)
  if a==B+40 and v&0x8000:self.txde.append(0)
  super().write(u,off,sz,v,ctx)
 def setup_bus(self):
  assert self.poll(59)[1]==(0 if self.cdb else 2)
  if self.cdb:
   assert self.poll(60)[:3]==[16,1,0]
   assert self.poll(119)[:3]==[16,1,0]
   assert self.poll(120)[:3]==[16,2,0]
   for k,x in [(0x35,16),(11,12),(12,138),(13,0),(14,138),(15,0),(2,17),(17,2)]:
    assert self.ctrl[k]==x and bytes([k|128,x]) in self.frames
   assert bytes([129,128]) in self.frames
  else:assert self.bus()[:3]==[0,2,0]
 def submit(self,q,ms=151):
  if self.cdb:
   assert crc(q)==0 # assumed U6 CRC gate, no such model in the controller itself
   self.rx=bytearray(q[:-2]);self.ctrl[16]|=2
   if not self.irq_mask:self.reg[C+16]&=~(1<<5)
   return self.poll(ms)
  for v in q:
   self.reg[U3+4]=v;self.reg[U3]=0xe0;self.poll(ms)
  return self.poll(ms+3)
def check(path):
 m=Board(path);mode='cdctl' if m.cdb else 'bypass'
 m.setup_bus()
 q=ask(mode,0x79);z=m.submit(q)
 assert z[:6]==[16 if m.cdb else 0,2,0,1,0,int(m.cdb)],z
 out=bytes(m.response)
 g=decode(mode,0x79,out)
 assert g and g['bus_mV']==23995 and g['sample_low16']==1 and g['temp_ok']==15 and not g['review'],(out,g)
 if not m.cdb:assert m.txde[-2:]==[1,0] and not m.reg[B+20]&0x8000
 m.response.clear()
 if m.cdb:
  m.submit(wire(bytes([13,12,2])+b'R5'),160)
  m.submit(wire(bytes([13,255,4])+b'R5?Z'),170)
  m.submit(wire(bytes([1,12,4])+b'R5?Z'),180)
 else:
  m.submit(b'R5?'+bytes(3),160)
  m.submit(b'R5',170)
  m.submit(b'R5',180)
 m.submit(wire(q[:-4]+b'!Z'),190)
 assert m.bus()[2:5]==[0,1,4] and not m.response,m.bus()
 m.submit(ask(mode,0xe1),220);m.poll(225)
 assert decode(mode,0xe1,bytes(m.response)) and m.bus()[3]==2
 log=m.serial();data=usbline(log.encode())
 assert data and data['queries']==2 and data['drop']==4 and not data['error'],log
 errors=[]
 cases=({'version':2,'no_irq':8,'serial_timeout':1,'overrun':4,'collision':4,'busy':16,'late':64} if m.cdb else
        {'uart_error':128,'mismatch':32,'timeout':32,'late':64,'collision':16})
 for case,expected in cases.items():
  t=Board(path)
  if case=='version':
   t.ctrl[0]=0x11;t.poll(60)
  elif case=='serial_timeout':
   t.no_spi=True;t.poll(60)
  else:
   t.setup_bus()
   if m.cdb:
    if case=='late':
     t.submit(q);t.ctrl[16]&=~32;t.poll(205)
    else:
     if case=='overrun':t.ctrl[16]|=8
     if case=='collision':t.ctrl[16]|=64
     if case=='busy':t.ctrl[16]&=~32
     if case=='no_irq':t.irq_mask=True
     t.submit(q)
   else:
    if case=='uart_error':t.reg[U3]|=8;t.poll(140)
    elif case in ('late','collision'):
     for v in q:t.reg[U3+4]=v;t.reg[U3]=0xe0;t.poll(150)
     if case=='collision':t.reg[U3]|=32
     t.poll(182)
    else:t.echo=case;t.submit(q)
  assert t.bus()[2]==expected,(case,t.bus())
  assert t.call()[2]&8 and t.reg[B+20]&4
  before=t.bus();t.poll(299);assert t.bus()==before
  if not t.cdb:assert not t.reg[B+20]&0x8000
  if t.cdb and t.bus()[0]==16:assert t.ctrl[2]==16
  errors.append(case)
 assert m.bus()[2]==0
 return dict(image=path.stem,bin_sha256=hashlib.sha256(path.with_suffix('.bin').read_bytes()).hexdigest(),
     mode=mode,passed=True,baud=115200,request=q.hex(' '),response=out.hex(' '),
     telemetry=log,error_cases=errors,good=2,ignored=4,irq_events=m.bus()[5],
     spi_Hz=562500 if m.cdb else None,write_motor_high=0,pwm_mux=0,CAN_TX_mailbox_write=0)
if __name__=='__main__':
 p=Path(sys.argv[1]);cases=[]
 for f in sorted(p.glob('R5_*.elf')):
  if f.stem.endswith(('CDCTL','Bypass')):
   cases.append(check(f));print(f.name,'passed')
 assert len(cases)==4
 (p/'RS485_model.json').write_text(json.dumps(dict(images=cases,
  limit='ARM instructions with scripted registers. U6 framed CRC assumed. No physical bus, rates, timing or electrical validation.'),indent=2)+'\n','utf8')

