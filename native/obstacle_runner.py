"""Attach obstacle-only route visualization to an ALREADY running ROS voxel feed."""
import argparse
import datetime
import hashlib
import ipaddress
import json
import os
import re
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import xmlrpc.client
ROOT=Path(__file__).resolve().parents[1]


def audio_command():
    onboard=Path('/home/unitree/miniforge3/envs/rl/bin/python')
    python=str(onboard) if onboard.is_file() else '/usr/bin/python3'
    env=dict(os.environ, PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1',
             OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
    for key in ('PYTHONHOME','PYTHONPATH'):env.pop(key,None)
    local=ROOT/'local/tamago-py310'
    if not onboard.is_file() and local.is_dir():
        env['PYTHONPATH']=str(local)
    return [python,'-u','-m','acoustic.listener'],env


def main():
    parser=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    mode_group=parser.add_mutually_exclusive_group()
    mode_group.add_argument('--remote-live',action='store_true',help='Enable real Go2 control after remote A+B authorization')
    mode_group.add_argument('--acoustic',action='store_true',help='Receive UDP bearings and preview only (no handoff)')
    parser.add_argument('--tamago',action='store_true',help='Exclusive local TAMAGO input, preview unless --remote-live')
    parser.add_argument('--device',help='ALSA hardware PCM, e.g. hw:2,0')
    parser.add_argument('--rate',type=int,choices=(16000,48000))
    parser.add_argument('--yaw-deg',type=float,help='Measured array +X angle from body forward, left positive')
    parser.add_argument('--check',action='store_true',help='TAMAGO asset and library check only')
    parser.add_argument('--acoustic-bind',type=ipaddress.IPv4Address,help='Local UDP address (default 127.0.0.1)')
    parser.add_argument('--acoustic-peer',type=ipaddress.IPv4Address,help='Allowed sender IPv4 (default 127.0.0.1)')
    parser.add_argument('--acoustic-port',type=int,help='UDP port (default 5005)')
    parser.add_argument('--mic-rotation-file',type=Path,help='Calibrated mic_array to body 3x3 JSON matrix')
    parser.add_argument('--seconds',type=float)
    parser.add_argument('--no-rviz',action='store_true')
    parser.add_argument('--settings',type=Path,default=ROOT/'config/native_obstacle_plan.json')
    parser.add_argument('--bird-session',action='store_true',help='TAMAGO live: A+B permits 60 seconds of listening and tracking')
    a=parser.parse_args()
    if a.bird_session and not (a.tamago and a.remote_live):
        parser.error('--bird-session requires TAMAGO remote-live')
    if a.tamago:
        if a.acoustic:parser.error('TAMAGO cannot use the UDP demo input')
        audio_cmd,audio_env=audio_command()
        if a.check:
            if a.remote_live:parser.error('--check cannot enable control')
            return subprocess.call(audio_cmd+['--check'],cwd=ROOT,env=audio_env)
        if not a.device or not re.fullmatch(r'hw:(?:CARD=)?[\w-]+,(?:DEV=)?[0-9]+',a.device):
            parser.error('select an eight-channel ALSA device with --device hw:CARD,DEV')
        if a.yaw_deg is None or not -180<=a.yaw_deg<=180:
            parser.error('supply calibrated --yaw-deg in [-180,180]')
        audio_cmd.extend(['--device',a.device,'--rate',str(a.rate or 16000),'--yaw-deg',str(a.yaw_deg)])
    elif a.check or any(x is not None for x in (a.device,a.rate,a.yaw_deg)):
        parser.error('microphone options require bin/go2-acoustic')
    if not a.acoustic and any(v is not None for v in (
            a.acoustic_bind,a.acoustic_peer,a.acoustic_port,a.mic_rotation_file)):
        parser.error('sound options require --acoustic')
    if a.acoustic_port is not None and not 1<=a.acoustic_port<=65535:
        parser.error('invalid UDP port')
    sound_preview=a.acoustic or (a.tamago and not a.remote_live)
    ros2=sound_preview and not Path('/opt/ros/noetic/setup.bash').exists()
    setup='/opt/ros/humble/setup.bash' if ros2 else '/opt/ros/noetic/setup.bash'
    if a.tamago and a.remote_live and not Path(setup).exists():
        parser.error('TAMAGO handoff requires the onboard ROS Noetic environment')
    if sound_preview and not Path(setup).exists():
        parser.error('acoustic preview requires ROS Noetic or Humble')
    if a.remote_live and a.settings.resolve() != (ROOT/'config/native_obstacle_plan.json').resolve():
        parser.error('remote-live requires the project obstacle settings')
    if a.seconds is not None and not 0<a.seconds<=3600:parser.error('seconds outside 0..3600')
    cfg=json.loads((ROOT/'config/native_lidar.json').read_text())
    prefix='tamago_' if a.tamago else ('acoustic_' if a.acoustic else 'obstacle_only_')
    run=ROOT/'logs'/(prefix+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    run.mkdir(parents=True,exist_ok=False)
    env=dict(os.environ,ROS_MASTER_URI='http://127.0.0.1:11311',ROS_IP='127.0.0.1',
        PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1',DISPLAY=cfg['display'],XAUTHORITY=str(Path.home()/'.Xauthority'))
    for key in ('ROS_HOSTNAME','PYTHONHOME','PYTHONPATH'):env.pop(key,None)
    if ros2:
        env=dict(os.environ,ROS_LOCALHOST_ONLY='1',PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1')
    stop=False;children=[];streams=[];commands=[];code=0
    worker=listener=audio_end=None
    mode='remote_live' if a.remote_live else 'obstacle_only_ground_preview'
    if a.acoustic:
        mode='acoustic_preview'
    if a.tamago:
        mode='tamago_remote_live' if a.remote_live else 'tamago_preview'
    record=dict(mode=mode, motion_commands_sent=None if a.remote_live else 0)
    def stopped(*_):
        nonlocal stop
        stop=True
    signal.signal(signal.SIGTERM,stopped);signal.signal(signal.SIGINT,stopped)
    signal.signal(signal.SIGHUP,stopped)
    def spawn(name,cmd,*,fds=(),sdk_env=None):
        command=cmd if sdk_env else ['/bin/bash','-c','source '+setup+' && exec "$@"','go2-obstacle-preview',*cmd]
        stream=(run/(name+'.log')).open('w');streams.append(stream)
        child=subprocess.Popen(command,cwd=ROOT,env=sdk_env or env,pass_fds=fds,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
        children.append(child);commands.append(dict(name=name,command=command,pid=child.pid))
        return child
    try:
        try:alive=ros2 or xmlrpc.client.ServerProxy(env['ROS_MASTER_URI']).getPid('/obstacle_preview_launcher')[0]==1
        except (OSError,xmlrpc.client.Error):alive=False
        if not alive:raise RuntimeError('Start the existing native voxel display / ROS master first; this launcher only subscribes.')
        planner=[sys.executable,str(ROOT/'native/obstacle_node.py'),'--settings',str(a.settings.resolve()),'--output',str(run)]
        if sound_preview:
            planner[1]=str(ROOT/'native/acoustic_preview.py')
            if ros2:planner.append('--ros2')
        if a.acoustic:
            planner.extend(['--bind',str(a.acoustic_bind or '127.0.0.1'),
                            '--peer',str(a.acoustic_peer or '127.0.0.1'),
                            '--port',str(a.acoustic_port or 5005)])
            if a.mic_rotation_file:planner.extend(['--mic-rotation-file',str(a.mic_rotation_file.resolve())])
        audio_fds=()
        if a.tamago:
            audio_end,source=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
            with source:
                listener=spawn('tamago',audio_cmd+['--fd',str(source.fileno())],
                               fds=(source.fileno(),),sdk_env=audio_env)
            audio_fds=(audio_end.fileno(),)
            planner.extend(['--tamago-fd',str(audio_end.fileno())])
        if a.remote_live:
            session_args=['--bird-session'] if a.bird_session else []
            planner.extend(session_args)
            print('REMOTE LIVE | A+B can authorize motion | LOG',run,flush=True)
            sdk_env=dict(env,PYTHONPATH='/home/unitree/unitree_sdk2_python',CYCLONEDDS_HOME=cfg['cyclonedds_home'],
                         LD_LIBRARY_PATH=cfg['cyclonedds_home']+'/lib:'+env.get('LD_LIBRARY_PATH',''))
            sdk_env.pop('PYTHONNOUSERSITE',None)
            ros_end,sdk_end=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
            with ros_end,sdk_end:
                node=spawn('planner',planner+['--handoff-fd',str(ros_end.fileno())],fds=(ros_end.fileno(),)+audio_fds)
                worker=spawn('handoff',['/home/unitree/miniforge3/envs/rl/bin/python','-u',str(ROOT/'control/planner_handoff.py'),
                    '--planner-fd',str(sdk_end.fileno()),'--launcher-pid',str(os.getpid()),'--iface',cfg['interface']]+session_args,
                    fds=(sdk_end.fileno(),),sdk_env=sdk_env)
        else:
            node=spawn('planner',planner,fds=audio_fds)
        if audio_end is not None:audio_end.close()
        view='native_obstacle_plan.rviz'
        if sound_preview:view='acoustic_humble.rviz' if ros2 else 'acoustic_noetic.rviz'
        if not a.no_rviz:spawn('rviz',['rviz2' if ros2 else 'rviz','-d',str(ROOT/'config'/view)])
        paths=['native/deskewed.py','native/obstacle_plan.py','native/pure_pursuit.py','native/local_ground.py','native/footprint_sweep.py','navigation/core.py',
               'native/obstacle_runner.py','config/'+view]
        paths.extend(['native/acoustic.py','native/acoustic_preview.py'] if sound_preview else
                     ['native/obstacle_node.py','native/marker_worker.py'])
        if a.tamago:
            paths.extend(['native/acoustic.py','native/tamago.py','config/acoustic.json','config/microphones.xml',
                          'acoustic/alsa.py','acoustic/listener.py','acoustic/music.py','acoustic/bird_localizer.py',
                          'acoustic/models/yamnet.tflite','acoustic/models/yamnet_class_map.csv'])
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
            if listener is not None and listener.poll() is not None:raise RuntimeError('TAMAGO exited: '+str(run/'tamago.log'))
            if worker is not None and worker.poll() is not None:raise RuntimeError('Handoff exited: '+str(run/'handoff.log'))
            if node.poll() is not None:raise RuntimeError('Planner exited: '+str(run/'planner.log'))
            time.sleep(.2)
    except Exception:
        code=1
        raise
    finally:
        if audio_end is not None:audio_end.close()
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
