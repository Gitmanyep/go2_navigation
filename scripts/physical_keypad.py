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
    def select(value):
        nonlocal key
        if value in KEYS:
            key=value
            state.set('当前 '+key)
    def send():
        nonlocal seq
        if rospy.is_shutdown():
            root.destroy()
            return
        seq+=1
        payload=dict(seq=seq,stamp_sec=rospy.Time.now().to_sec(),frame_id='body',kind='direction',
                     vector=[*KEYS[key],0],confidence=1.,valid=key!='5',source_id='operator',session_id=session)
        pub.publish(String(data=json.dumps(payload)))
        root.after(100,send)
    root.bind('<KeyPress>',lambda event:select(event.keysym.replace('KP_','')))
    root.bind('<FocusOut>',lambda event:select('5'))
    root.bind('<Escape>',lambda event:root.destroy())
    root.after(0,send)
    root.mainloop()
if __name__=='__main__':
    main()
