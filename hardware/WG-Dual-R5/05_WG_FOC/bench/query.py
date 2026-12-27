"""R5 non-motion bench diagnostics. Default: run offline tests only.
For an isolated setup, use --mode usb, cdctl or bypass with an explicit --port.
Only the latter two send a single readout request, never any control command.
"""
import argparse,json,struct,sys,time,os
from pathlib import Path
KEYS=('hz mask ms sample alarms clr_high AU AV AW BU BV BW bus_raw bus_mV boardA boardB motorA motorB '
      'temp_ok spi_ok can_rx can_live can_drop can_ests isr_last isr_max hallA hallB epoch sequence').split()
MORE='link version ready error queries drop irq_seen'.split()
def crc(data):
    x=0xffff
    for b in data:
        x^=b
        for i in range(8):x=(x>>1)^(0xa001 if x&1 else 0)
    return x
def wire(data):
    return data+struct.pack('<H',crc(data))
def ask(mode,key):
    q=bytes((82,53,63,key))
    if mode=='cdctl':return wire(bytes([13,12,len(q)])+q)
    if mode=='bypass':return wire(q)
    raise ValueError('No request on USB')
def explain(d):
    if not 0<=d['temp_ok']<=15 or not 0<=d['clr_high']<=3 or d['bus_mV']>52000:return None
    f=d['alarms']
    flags=[name for i,name in enumerate(('ADC','SPI','CAN','RS485','CLOCK','CPU','CLEAR')) if f&(1<<i)]
    if f&~127:flags.append('UNKNOWN')
    if d['clr_high']:flags.append('CLR_HIGH')
    if d['temp_ok']&3!=3:flags.append('BOARD_NTC')
    if not 10500<=d['bus_mV']<=25500:flags.append('BUS_RECHECK')
    if 'error' in d and d['error']:flags.append('BUS_CHECK')
    if d.get('link')==1 and 'version' in d and d['version']!=16:flags.append('U6_VERSION')
    d['review']=flags
    d['motor_probe_missing']=[x for i,x in enumerate(('A','B'))if not d['temp_ok']&(4<<i)]
    return d
def usbline(data):
    parts=data.rstrip(b'\r\n').split(b',')
    if parts[0]!=b'R5' or len(parts) not in (31,38):return None
    if any(not v.isdigit() or len(v)>10 or int(v)>0xffffffff for v in parts[1:]):return None
    d=dict(zip(KEYS+MORE,map(int,parts[1:])))
    if d['hz'] not in (144000000,288000000) or d['mask']>7 or any(d[k]>4095 for k in KEYS[6:13]+KEYS[14:18]):return None
    if d['spi_ok']>3 or d['can_live']>1 or d['epoch']>65535 or d['sequence']>65535:return None
    if d['bus_mV']!=(d['bus_raw']*3300*157+20480)//40960:return None
    if 'link' in d and (d['link'] not in (1,2) or d['ready']>2):return None
    return explain(d)
def decode(mode,key,data):
    """At most one exact answer or a request echo followed by the answer."""
    query=ask(mode,key)
    if data.startswith(query):data=data[len(query):]
    if mode=='cdctl':
        if len(data)!=17 or data[:3]!=bytes([12,13,12]) or crc(data):return None
        v=data[3:-2]
    else:
        if len(data)!=14 or crc(data):return None
        v=data[:-2]
    if v[:3]!=b'R5'+bytes([key]) or v[3]!=(1 if mode=='cdctl' else 2):return None
    d=dict(zip('link alarms bus_mV temp_ok clr_high sample_low16'.split(),struct.unpack('<BHHBBH',v[3:])))
    return explain(d)
def receive(port,mode,key,timeout):
    start=time.monotonic();acc=bytearray()
    if mode!='usb':
        q=ask(mode,key)
        if port.write(q)!=len(q):raise IOError('Short write')
        port.flush()
    while time.monotonic()-start<timeout:
        acc+=port.read(min(max(1,port.in_waiting),512))
        if len(acc)>1024:raise ValueError('Unexpected stream. Check your assembly and UART.')
        if mode=='usb':
            while b'\n' in acc:
                msg,_,acc=acc.partition(b'\n')
                result=usbline(bytes(msg))
                if result is not None:return result
        else:
            result=decode(mode,key,bytes(acc))
            if result is not None:return result
    raise TimeoutError('No matching diagnostic reply. Check wiring, power, firmware and isolating test setup.')
def test():
    assert crc(b'123456789')==0x4b37
    z=[144000000,1,501,501,0,0]+[2048]*6+[1897,23995]+[2048]*4+[15,0]+[0]*10
    line=b'R5,'+','.join(map(str,z)).encode()+b'\r\n'
    assert len(z)==30 and usbline(line)['bus_mV']==23995
    assert usbline(line.replace(b'1897',b'4096')) is None and usbline(line[:-5]) is None
    assert usbline(line[:-2]+b',1,16,2,0,32,1,33\r\n')['irq_seen']==33
    class Port:
        def __init__(self,chunk,mode):self.buf=b'fragment\n'+line if mode=='usb' else b'';self.chunk=chunk;self.n=0
        def flush(self):pass
        @property
        def in_waiting(self):return min(len(self.buf),self.chunk)
        def read(self,n):
            part=self.buf[:n];self.buf=self.buf[n:];return part
        def write(self,b):
            assert b==ask(mode,0x79)
            self.n+=1;self.buf=b+reply;return len(b)
    rejects=0
    for mode in ('usb','cdctl','bypass'):
        if mode!='usb':
            k=0x79
            v=struct.pack('<3sBHHBBH',b'R5y',1 if mode=='cdctl' else 2,0,23995,15,0,5211)
            reply=wire((b'\x0c\x0d\x0c' if mode=='cdctl' else b'')+v)
            assert decode(mode,k,reply)['sample_low16']==5211
            for i in range(len(reply)*8):
                tmp=bytearray(reply);tmp[i//8]^=1<<(i%8)
                assert decode(mode,k,tmp) is None
                rejects+=1
            for wrong in (ask(mode,k),reply[:-1],reply+b'\0',b'\x00'+reply):
                assert decode(mode,k,wrong) is None
            assert decode(mode,k-1,reply) is None
            assert decode(('bypass' if mode=='cdctl' else 'cdctl'),k,reply) is None
        for chunk in [1,2,3,4,7,15,32,128]:
            port=Port(chunk,mode)
            d=receive(port,mode,0x79,.3)
            assert d and not d['review'] and d['bus_mV']==23995 and port.n==(mode!='usb')
    print('PASS 24 serial fragment modes, %d single-bit corruptions, wrong key/interface/length and echoed query.'%rejects)
    for name in ['cdctl','bypass']:print(name,ask(name,0x79).hex(' '))
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--test',action='store_true')
    ap.add_argument('--mode',choices=('usb','cdctl','bypass'),default='usb')
    ap.add_argument('--port',help='Explicit dedicated serial adapter on isolated R5 bench only')
    ap.add_argument('--log',type=Path,help='Inspect a captured USB log offline')
    ap.add_argument('--timeout',type=float,default=2.)
    a=ap.parse_args()
    if a.test or not (a.port or a.log):
        if not __debug__:ap.error('Keep assertions enabled')
        test();return 0
    if a.log:
        if a.port or a.mode!='usb':ap.error('Only use --log with a USB log and no live port')
        lines=list(filter(None,a.log.read_bytes().splitlines()))
        rows=[usbline(s) for s in lines]
        skipped=sum(x is None for x in rows); rows=[x for x in rows if x is not None]
        if not rows:raise ValueError('No valid R5 CSV lines')
        delta=lambda x,y,k:(y[k]-x[k])&0xffffffff
        suspect=[b['ms']for a,b in zip(rows,rows[1:])if not 245<=delta(a,b,'ms')<=255 or
                 delta(a,b,'sample')!=delta(a,b,'ms') or a['hz']!=b['hz'] or a['mask']!=b['mask']]
        findings=sorted(set(k for z in rows for k in z['review']))
        print(json.dumps(dict(rows=len(rows),invalid=skipped,check_intervals_ms=suspect,
             review=findings,peak_ticks=max(t['isr_max']for t in rows),last=rows[-1]),indent=2))
        return 2 if len(rows)<2 or skipped or suspect or findings else 0
    if not 0.5<=a.timeout<=15:ap.error('Timeout range 0.5 to 15 seconds')
    try:import serial
    except ImportError:ap.error('Live serial use requires pyserial')
    with serial.Serial(a.port,115200,timeout=.025,write_timeout=1,xonxoff=False,rtscts=False,dsrdtr=False)as port:
        port.reset_input_buffer()
        d=receive(port,a.mode,os.urandom(1)[0],a.timeout)
    print(json.dumps(d,indent=2))
    return 2 if d['review'] else 0
if __name__=='__main__':
    try:sys.exit(main())
    except (ValueError,OSError) as exc:print(exc,file=sys.stderr);sys.exit(1)

