"""Publish a body-frame direction for the physical ROS planning preview."""
import json
import tkinter as tk
import uuid
import rospy
from std_msgs.msg import String

KEYS = {'7':(1,1),'8':(1,0),'9':(1,-1),'4':(0,1),'5':(0,0),'6':(0,-1),
        '1':(-1,1),'2':(-1,0),'3':(-1,-1)}
def main():
    rospy.init_node('go2_physical_direction_keypad',anonymous=True)
    pub = rospy.Publisher('/go2/navigation/direction',String,queue_size=1)
    root = tk.Tk()
    root.title('Go2 | 实物规划方向')
    label = tk.Label(root,text='7 ↖     8 ↑     9 ↗\n4 ←     5 清除     6 →\n1 ↙     2 ↓     3 ↘',font=('',20))
    label.pack()
    state = tk.StringVar(value='当前 5')
    tk.Label(root,textvariable=state).pack()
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
        nonlocal key,command_id
        if value in KEYS:
            key=value
            command_id+=1
            state.set('当前 %s  ·  #%d' % (key, command_id))
            send(periodic=False)
    def send(periodic=True):
        nonlocal seq
        if rospy.is_shutdown():
            if periodic:root.destroy()
            return
        seq+=1
        payload=dict(seq=seq,command_id=command_id,stamp_sec=rospy.Time.now().to_sec(),frame_id='body',kind='direction',
                     vector=[*KEYS[key],0],confidence=1.,valid=key!='5',source_id='operator',session_id=session)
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
