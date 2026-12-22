"""Publish a body-frame direction for the physical ROS planning preview."""
import json
import tkinter as tk
import time
import uuid
import rospy
from std_msgs.msg import String

KEYS = {'7':(1,1),'8':(1,0),'9':(1,-1),'4':(0,1),'5':(0,0),'6':(0,-1),
        '1':(-1,1),'2':(-1,0),'3':(-1,-1)}
REASONS = dict(waiting_for_deskewed_ground='等待去畸变点云复核',column_conflict='同格有冲突回波', incomplete_quadrants='四象限未覆盖',
    neighbour_conflict='邻格有冲突回波', neighbour_missing='邻格缺测', coverage_edge='覆盖边缘',
    previous_xyz_not_reclassified='原风险位置未确认为地面', repeated_cloud='体素重复',
    collecting_frames='正在累计', ground_missing='地面缺测',
    waiting_for_new_cloud='等待新体素', obstacle='当前有障碍', low_return='当前有低矮回波',
    missing_review_evidence='缺少复核证据', invalid_observation='观测无效',review_ended='复核已结束')


def main():
    rospy.init_node('go2_physical_direction_keypad',anonymous=True)
    pub = rospy.Publisher('/go2/navigation/direction',String,queue_size=1)
    root = tk.Tk()
    root.title('Go2 | 实物规划方向')
    label = tk.Label(root,text='7 ↖     8 ↑     9 ↗\n4 ←     5 清除     6 →\n1 ↙     2 ↓     3 ↘',font=('',20))
    label.pack()
    state = tk.StringVar(value='当前 5')
    tk.Label(root,textvariable=state).pack()
    review_label = tk.Label(root)
    latest = None
    restart = False
    def receive(msg):
        nonlocal latest
        status = json.loads(msg.data)
        latest = (time.monotonic(),status.get('timing',{}).get('start_review'))
    sub = rospy.Subscriber('/go2/obstacle_preview/status',String,receive,queue_size=1)
    session = uuid.uuid4().hex
    seq,key = 0,'5'
    command_id = 0
    held = set()
    releasing = {}
    def release(event):
        # X11 auto-repeat may emit a release/press pair with the same timestamp.
        releasing[event.keycode] = event.time
    def press(event):
        code = event.keycode
        released = releasing.pop(code,None)
        # Clearing must work even if key-up was delivered to another window.
        if (event.keysym.replace('KP_','') != '5' and code in held
                and (released is None or released == event.time)):
            return
        held.add(code)
        select(event.keysym.replace('KP_',''))
    def close(_=None):
        try:
            if not rospy.is_shutdown():
                select('5')
        finally:
            root.destroy()

    def select(value):
        nonlocal key,restart,command_id
        if value.lower()=='r' and key=='5':
            restart = True
        if value in KEYS:
            restart=False
            key=value
            command_id+=1
            state.set('当前 %s  ·  #%d' % (key, command_id))
            send(periodic=False)
    def send(periodic=True):
        nonlocal seq,restart
        if rospy.is_shutdown():
            if periodic:root.destroy()
            return
        seq+=1
        payload=dict(seq=seq,command_id=command_id,stamp_sec=rospy.Time.now().to_sec(),frame_id='body',kind='direction',
                     vector=[*KEYS[key],0],confidence=1.,valid=key!='5',source_id='operator',session_id=session)
        info = latest[1] if latest and time.monotonic()-latest[0]<.5 else None
        if info:
            text = '起步格 (%.2f, %.2f) m' % tuple(info['cell_xy'])
            text += '\n%s · %d 帧' % (REASONS.get(info['reason'],info['reason']),info.get('frames',0))
            if info.get('active'):
                text += '\n已请求重新复核'
            elif info['reason'] in ('obstacle','low_return','invalid_observation','review_ended'):
                text += '\n当前不可复核'
            elif key=='5':
                text += '\nR 重新复核（不启动）'
            else:
                text += '\n5 清除方向后可复核'
            review_label.config(text=text)
            if not review_label.winfo_manager():
                review_label.pack()
            if key=='5' and restart and not info.get('active'):
                payload['review_xy']=info['cell_xy']
        else:
            review_label.pack_forget()
        restart=False
        pub.publish(String(data=json.dumps(payload)))
        if periodic:
            root.after(100,send)
    root.bind('<KeyPress>',press)
    root.bind('<KeyRelease>',release)
    # Focusing RViz leaves the operator's selected direction and heartbeat intact.
    tk.Label(root,text='切换窗口保持方向 · 5 清除 · Esc 退出').pack()
    root.protocol('WM_DELETE_WINDOW',close)
    root.bind('<Escape>',close)
    root.after(0,send)
    root.mainloop()
if __name__=='__main__':
    main()
