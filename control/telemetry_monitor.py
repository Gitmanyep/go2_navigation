#!/usr/bin/env python3
"""Read-only speed monitor; live mode only subscribes to rt/sportmodestate."""
import argparse
import hashlib
import json
import math
import signal
import threading
from pathlib import Path
from telemetry import TelemetryRecorder


def connect(callback,iface):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
    ChannelFactoryInitialize(0,iface)
    subscriber=ChannelSubscriber('rt/sportmodestate',SportModeState_)
    subscriber.Init(callback,1)
    return subscriber


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--live',action='store_true',required=True)
    p.add_argument('--iface',default='eth0')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--headless',action='store_true')
    p.add_argument('--seconds',type=float,help='Optional bounded recording duration')
    a=p.parse_args()
    if a.seconds is not None and (not math.isfinite(a.seconds) or a.seconds<=0):p.error('seconds must be positive and finite')
    if a.headless and a.seconds is None:p.error('headless mode requires --seconds')
    recorder=TelemetryRecorder(a.output,source='robot_internal_estimate')
    meta=dict(mode='live_readonly',iface=a.iface,
              robot_motion_backend_enabled=False,control_apis_used=[],topic='rt/sportmodestate',
              sample_period_s=.05,reception_timeout_s=.3,source='robot_internal_estimate',
              source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (a.output/'metadata.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n')
    finished=threading.Event()
    print('READONLY_MONITOR',meta['mode'],'OUTPUT',a.output,flush=True)
    try:
        subscriber=connect(recorder.observe,a.iface)  # Keep the subscription alive.
        if a.headless:
            signal.signal(signal.SIGTERM,lambda *_:finished.set())
            signal.signal(signal.SIGINT,lambda *_:finished.set())
            finished.wait(a.seconds)
            print(json.dumps(recorder.snapshot(),ensure_ascii=False),flush=True)
        else:
            import tkinter as tk
            from tkinter import ttk
            import tkinter.font as tkfont
            root=tk.Tk();root.title('Go2 只读速度监测 — 实机反馈')
            root.geometry('940x720')
            family='fangsong ti' if 'fangsong ti' in set(tkfont.families(root)) else 'Sans'
            tkfont.nametofont('TkDefaultFont').configure(family=family,size=12)
            panel=ttk.Frame(root,padding=12);panel.pack(fill='both',expand=True)
            ttk.Label(panel,text='只读订阅：不接管、不站起、不发送速度',font=(family,16)).pack(pady=5)
            ttk.Label(panel,text='数值来自机内估计；位移可能漂移。坐标系未标定时，不把 vx 直接当机身前向速度。',wraplength=900).pack(pady=4)
            status=tk.StringVar();values=tk.StringVar();stats=tk.StringVar();notice=tk.StringVar()
            ttk.Label(panel,textvariable=status,font=(family,14)).pack(pady=4)
            ttk.Label(panel,textvariable=values,font=(family,14),wraplength=900).pack(pady=4)
            ttk.Label(panel,textvariable=stats,wraplength=900).pack(pady=4)
            row=ttk.Frame(panel);row.pack(pady=5)
            def reset():
                recorder.reset();notice.set('统计起点已重置；之前的 CSV 数据仍保留。')
            def save():
                try:recorder.save_summary();notice.set('本段统计已保存到 segments.jsonl')
                except OSError as exc:notice.set('保存失败：'+str(exc))
            ttk.Button(row,text='重置统计起点',command=reset).pack(side='left',padx=5)
            ttk.Button(row,text='保存当前统计',command=save).pack(side='left',padx=5)
            canvas=tk.Canvas(panel,width=900,height=300,bg='#f7fafc');canvas.pack(fill='both',expand=True,pady=6)
            ttk.Label(panel,textvariable=notice,wraplength=900).pack(pady=3)
            ttk.Label(panel,text='连续保存 feedback.csv；关闭时保存统计。目录：'+str(a.output),wraplength=900).pack(pady=4)
            def fmt(value,unit=''):return '不可用' if value is None else '%.3f%s'%(value,unit)
            def refresh():
                state=recorder.snapshot();sample=state['latest'];fresh=state['fresh']
                status.set('反馈接收正常，年龄 %.2fs'%state['receive_age_s'] if fresh else '未收到反馈／数据过期，当前速度不可用')
                if sample and fresh:
                    values.set('机内估计：平面速度 '+fmt(sample['speed'],' m/s')+'；转向角速度 '+fmt(sample['yaw_rate'],' rad/s')+
                               '\n原始速度分量 v=(%.3f, %.3f, %.3f) m/s'%tuple(sample['velocity']))
                else:values.set('当前平面速度：不可用；当前转向角速度：不可用')
                stats.set('本段峰值：速度 '+fmt(state['peak_speed_mps'],' m/s')+'；角速度 '+fmt(state['peak_yaw_rate_rps'],' rad/s')+
                          '\n估计直线位移 '+fmt(state['displacement_m'],' m')+'；累计航向变化 '+fmt(math.degrees(state['yaw_change_rad']) if state['yaw_change_rad'] is not None else None,'°')+
                          '；无效样本 %s'%state['invalid_samples'])
                if state['write_error']:notice.set('数据文件写入异常：'+state['write_error'])
                with recorder.lock:history=list(recorder.history)
                canvas.delete('all');width=max(200,canvas.winfo_width());height=max(150,canvas.winfo_height())
                for index,(key,label,color) in enumerate((('speed','平面速度 m/s','#2166ac'),('yaw_rate','转向角速度 rad/s','#b35806'))):
                    top=15+index*height/2;bottom=(index+1)*height/2-15;left=145;right=width-15
                    series=[x for x in history if history and x['received']>=history[-1]['received']-15]
                    limit=max([1.]+[abs(x[key]) for x in series if x[key] is not None])*1.1
                    center=(top+bottom)/2;scale=(bottom-top)/(2*limit)
                    canvas.create_text(8,top+15,text=label,anchor='w',fill=color)
                    canvas.create_text(8,top+35,text='范围 ±%.2f'%limit,anchor='w')
                    canvas.create_line(left,center,right,center,fill='#b7c2cc')
                    previous=None
                    for x in series:
                        if x[key] is None:previous=None;continue
                        point=(right-(series[-1]['received']-x['received'])/15*(right-left),center-x[key]*scale)
                        if previous and x['received']-previous[0]<=.3:canvas.create_line(*previous[1],*point,fill=color,width=2)
                        previous=(x['received'],point)
                if not finished.is_set():root.after(100,refresh)
            def close():finished.set();root.destroy()
            root.protocol('WM_DELETE_WINDOW',close)
            signal.signal(signal.SIGTERM,lambda *_:root.after(0,close))
            signal.signal(signal.SIGINT,lambda *_:root.after(0,close))
            if a.seconds is not None:root.after(int(a.seconds*1000),close)
            root.after(100,refresh);root.mainloop()
    finally:
        finished.set()
        recorder.close()
    return 0


if __name__=='__main__':raise SystemExit(main())
