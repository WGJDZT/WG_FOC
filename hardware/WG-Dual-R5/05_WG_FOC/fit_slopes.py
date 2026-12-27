"""Offline bench fit only. No device access or automatic parameter deployment."""
import argparse,csv,json,math,statistics,hashlib,sys
from pathlib import Path
channels=[a+'_'+p for a in 'AB' for p in 'UVW']+['VDC']
header=['board_id','channel','point','reference_A_or_V','vref_V','adc_mean','adc_sigma','samples']
def require(ok,s):
    if not ok:raise ValueError(s)
def write_template(path):
    with path.open('x',newline='',encoding='utf-8-sig') as f:
        w=csv.writer(f);w.writerow(header)
        for ch in channels:
            tags=('low','mid','high') if ch=='VDC' else ('negative2','negative1','zero','positive1','positive2')
            for tag in tags:w.writerow(['',ch,tag,'','','','',''])
def fit(rows):
    curves={ch:[] for ch in channels};ids=set();vdd=[]
    for n,row in enumerate(rows,2):
        require(len(row)==len(header),f'第 {n} 行列数错误')
        bid,ch,tag,*vals=[t.strip()for t in row]
        require(bid and tag and ch in channels,f'第 {n} 行缺样板号、记录点或通道不符')
        ids.add(bid)
        try:
            x,ref,c,sig,ns=[float(q) for q in vals]
        except ValueError:raise ValueError(f'第 {n} 行缺数值或数值格式错误') from None
        require(all(math.isfinite(k)for k in [x,ref,c,sig,ns]),f'第 {n} 行非有限数')
        require(ns.is_integer() and 256<=ns<=1000000 and 0<=sig<=4 and 3.15<=ref<=3.45,
                f'第 {n} 行样本数、噪声或 VREF 超出初筛范围')
        if ch=='VDC':require(12<=x<=24 and 850<=c<=2100,f'第 {n} 行母线工作点超限')
        else:require(abs(x)<=1 and 1700<=c<=2400,f'第 {n} 行偏离低电流标定范围')
        vdd.append(ref);curves[ch].append((x,c,ref))
    require(len(ids)==1,'每份文件限同一块实板')
    require(max(vdd)-min(vdd)<=.0050001,'VREF 漂移超过 5 mV，请检查测量参考')
    report={'board':next(iter(ids)),'status':'for review only','vref_mean_V':statistics.mean(vdd),'channels':{}}
    for ch,data in curves.items():
        bus=ch=='VDC'
        pts=sorted(data);x=[q[0]for q in pts];y=[q[1]*q[2]*1000/4096 for q in pts]
        require(len(pts)>=(3 if bus else 5),ch+' 样本点不足')
        dx=2 if bus else .15
        require(all(b-a>=dx-1e-8 for a,b in zip(x,x[1:])),ch+' 参考点太密或有重复')
        require(all(b>a for a,b in zip(y,y[1:])),ch+' 符号、相序或单调性错误')
        if bus:require(max(x)-min(x)>=6,ch+' 电压跨度不足')
        else:
            require(min(x)<=-.65 and max(x)>=.65 and sum(t<-.01 for t in x)>=2
                    and sum(t>.01 for t in x)>=2 and min(map(abs,x))<=.005,ch+' 缺正负方向、零点或量程不足')
        xm=statistics.mean(x);ym=statistics.mean(y)
        m=sum((a-xm)*(b-ym)for a,b in zip(x,y))/sum((a-xm)**2 for a in x)
        intercept=ym-m*xm
        if bus:
            require(abs(intercept)<=3.0,ch+' 非零截距异常，先核对参考表和接线')
            m=sum(a*b for a,b in zip(x,y))/sum(a*a for a in x)
            require(15.2<=1000/m<=16.2,ch+' 分压比超出初筛范围')
            report['bus_ratio']=1000/m
            res=[b-m*a for a,b in zip(x,y)]
        else:
            require(45<=m<=55,ch+' 灵敏度超出初筛范围')
            require(1800<=intercept*4096/(report['vref_mean_V']*1000)<=2296,ch+' 截距偏离校零范围')
            res=[b-m*a-intercept for a,b in zip(x,y)]
            side=[]
            for sign in [-1,1]:
                q=max((a*sign,b) for a,b in zip(x,y))
                side.append((q[1]-intercept)*sign/q[0])
            require(abs(side[0]-side[1])<=2.0,ch+' 正负两端偏差过大')
        worst=max(map(abs,res))
        require(worst<=(2 if bus else .8),ch+' 线性残差超限')
        report['channels'][ch]=dict(samples=len(x),slope_mV_per_unit=m,intercept_mV=intercept,
                                     residual_max_mV=worst,rmse_mV=math.sqrt(statistics.mean(v*v for v in res)))
    m=[report['channels'][ch]['slope_mV_per_unit'] for ch in channels[:-1]]
    report['mv_per_amp']=[m[:3],m[3:]]
    return report
def exercise():
    data=[]
    for i,ch in enumerate(channels):
        for j,x in enumerate([12,17,23] if ch=='VDC' else [-.9,-.4,0,.4,.9]):
            y=x/15.67 if ch=='VDC' else 1.65+.001*(i-2)+x*(.048+.0009*i)
            data.append(['synthetic',ch,str(j),str(x),'3.3',str(y*4096/3.3),'1.2','512'])
    r=fit(data)
    assert abs(r['bus_ratio']-15.67)<1e-8
    assert all(abs(x-48-.9*i)<1e-8 for i,x in enumerate(sum(r['mv_per_amp'],[])))
    cases=[(0,0,'bad_id'),(3,1,'A_B'),(1,3,'nan'),(1,4,'3.16'),(1,4,'3.51'),
           (2,5,'nan'),(4,5,'2020'),(0,5,'2070'),(0,6,'5'),(0,7,'1'),(0,7,'256.5'),
           (2,5,'2050'),(0,3,'-.1'),(32,3,'26'),(32,5,'2650'),(0,2,''),(5,1,'A_W'),
           (0,3,'-1.1'),(0,0,''),(2,3,'0.05'),(0,3,'-0.75'),(2,7,'')]
    for i,k,v in cases:
        changed=[t.copy()for t in data];changed[i][k]=v
        try:fit(changed)
        except ValueError:continue
        raise AssertionError((i,k,v))
    try:fit(data[:-1])
    except ValueError:pass
    else:raise AssertionError('missing row')
    print('PASS  7 synthetic slopes recovered, %d invalid input sets rejected. No physical calibration.'%(len(cases)+1))
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input',type=Path,nargs='?');p.add_argument('output',type=Path,nargs='?')
    p.add_argument('--template',type=Path);p.add_argument('--test',action='store_true')
    a=p.parse_args()
    if a.template:write_template(a.template)
    elif a.test:exercise()
    elif not a.input or not a.output:p.error('input.csv output.json')
    else:
        try:
            with a.input.open(encoding='utf-8-sig',newline='')as f:
                tab=csv.reader(f)
                require(next(tab,[])==header,'表头不匹配')
                result=fit(tab)
            result['csv_sha256']=hashlib.sha256(a.input.read_bytes()).hexdigest()
            with a.output.open('x',encoding='utf8') as f:json.dump(result,f,indent=2,ensure_ascii=False)
            print('待人工复核。不会刷写设备或更改参数。')
        except (ValueError,OSError,csv.Error)as e:sys.exit('未输出可用参数。'+str(e))

