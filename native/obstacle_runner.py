"""Attach obstacle-only route visualization to an ALREADY running ROS voxel feed."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import xmlrpc.client
ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    parser.add_argument('--remote-live',action='store_true',help='Enable real Go2 control after remote A+B authorization')
    parser.add_argument('--seconds',type=float)
    parser.add_argument('--no-rviz',action='store_true')
    parser.add_argument('--settings',type=Path,default=ROOT/'config/native_obstacle_plan.json')
    a=parser.parse_args()
    if a.remote_live and a.settings.resolve() != (ROOT/'config/native_obstacle_plan.json').resolve():
        parser.error('remote-live requires the project obstacle settings')
    if a.seconds is not None and not 0<a.seconds<=3600:parser.error('seconds outside 0..3600')
    cfg=json.loads((ROOT/'config/native_lidar.json').read_text())
    run=ROOT/'logs'/('obstacle_only_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    run.mkdir(parents=True,exist_ok=False)
    env=dict(os.environ,ROS_MASTER_URI='http://127.0.0.1:11311',ROS_IP='127.0.0.1',
        PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1',DISPLAY=cfg['display'],XAUTHORITY=str(Path.home()/'.Xauthority'))
    for key in ('ROS_HOSTNAME','PYTHONHOME','PYTHONPATH'):env.pop(key,None)
    stop=False;children=[];streams=[];commands=[];code=0
    worker=None
    mode='remote_live' if a.remote_live else 'obstacle_only_ground_preview'
    record=dict(mode=mode, motion_commands_sent=None if a.remote_live else 0)
    def stopped(*_):
        nonlocal stop
        stop=True
    signal.signal(signal.SIGTERM,stopped);signal.signal(signal.SIGINT,stopped)
    signal.signal(signal.SIGHUP,stopped)
    def spawn(name,cmd,*,fds=(),sdk_env=None):
        command=cmd if sdk_env else ['/bin/bash','-c','source /opt/ros/noetic/setup.bash; exec "$@"','go2-obstacle-preview',*cmd]
        stream=(run/(name+'.log')).open('w');streams.append(stream)
        child=subprocess.Popen(command,cwd=ROOT,env=sdk_env or env,pass_fds=fds,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
        children.append(child);commands.append(dict(name=name,command=command,pid=child.pid))
        return child
    try:
        try:alive=xmlrpc.client.ServerProxy(env['ROS_MASTER_URI']).getPid('/obstacle_preview_launcher')[0]==1
        except (OSError,xmlrpc.client.Error):alive=False
        if not alive:raise RuntimeError('Start the existing native voxel display / ROS master first; this launcher only subscribes.')
        planner=[sys.executable,str(ROOT/'native/obstacle_node.py'),'--settings',str(a.settings.resolve()),'--output',str(run)]
        if a.remote_live:
            print('REMOTE LIVE | A+B can authorize motion | LOG',run,flush=True)
            sdk_env=dict(env,PYTHONPATH='/home/unitree/unitree_sdk2_python',CYCLONEDDS_HOME=cfg['cyclonedds_home'],
                         LD_LIBRARY_PATH=cfg['cyclonedds_home']+'/lib:'+env.get('LD_LIBRARY_PATH',''))
            sdk_env.pop('PYTHONNOUSERSITE',None)
            ros_end,sdk_end=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
            with ros_end,sdk_end:
                node=spawn('planner',planner+['--handoff-fd',str(ros_end.fileno())],fds=(ros_end.fileno(),))
                worker=spawn('handoff',['/home/unitree/miniforge3/envs/rl/bin/python','-u',str(ROOT/'control/planner_handoff.py'),
                    '--planner-fd',str(sdk_end.fileno()),'--launcher-pid',str(os.getpid()),'--iface',cfg['interface']],
                    fds=(sdk_end.fileno(),),sdk_env=sdk_env)
        else:
            node=spawn('planner',planner)
        if not a.no_rviz:spawn('rviz',['rviz','-d',str(ROOT/'config/native_obstacle_plan.rviz')])
        paths=['native/deskewed.py','native/obstacle_plan.py','native/pure_pursuit.py','native/local_ground.py','native/footprint_sweep.py','navigation/core.py',
               'native/obstacle_node.py','native/marker_worker.py','native/obstacle_runner.py','config/native_obstacle_plan.rviz']
        if a.remote_live:
            paths.extend(['control/plan_link.py','control/planner_handoff.py','control/remote_handoff_preview.py',
                          'control/factory_backend.py','control/manual_panel.py'])
        hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths}
        hashes[str(a.settings.resolve())]=hashlib.sha256(a.settings.read_bytes()).hexdigest()
        rev=subprocess.run(['git','rev-parse','HEAD'],cwd=ROOT,text=True,capture_output=True).stdout.strip()
        (run/'metadata.json').write_text(json.dumps(dict(source=str(ROOT),commit=rev,sha256=hashes,commands=commands,
            settings=json.loads(a.settings.read_text()),**record),indent=2))
        print(mode,'SOURCE',ROOT,'LOG',run,flush=True)
        start=time.monotonic()
        while not stop and (a.seconds is None or time.monotonic()-start<a.seconds):
            if worker is not None and worker.poll() is not None:raise RuntimeError('Handoff exited: '+str(run/'handoff.log'))
            if node.poll() is not None:raise RuntimeError('Planner exited: '+str(run/'planner.log'))
            time.sleep(.2)
    except Exception:
        code=1
        raise
    finally:
        if worker is not None and worker.poll() is None:
            worker.terminate()
            # Keep the peer alive while the worker stops and releases ownership.
            if worker.wait()!=0:
                code=1
                print('Check stop and API release in',run/'handoff.log',flush=True)
        for child in reversed(children):
            if child.poll() is None:os.killpg(child.pid,signal.SIGTERM)
        for child in children:
            try:child.wait(timeout=4)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        for stream in streams:stream.close()
        (run/'exit.json').write_text(json.dumps(dict(exit_code=code,time=datetime.datetime.now().isoformat(),**record)))
    return code


if __name__=='__main__':raise SystemExit(main())
