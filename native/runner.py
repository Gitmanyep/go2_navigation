"""Start all native Go2 viewing processes from the current Git checkout."""
import argparse,datetime,hashlib,json,os,signal,subprocess,sys,time,xmlrpc.client
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:sys.path.insert(0,str(ROOT))

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float)
    parser.add_argument('--no-rviz',action='store_true')
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--rolling',action='store_true',help='Native rolling terrain preview; no global mapping')
    mode.add_argument('--voxel',action='store_true',help='Native App voxel display; height coloring, not terrain cost')
    parser.add_argument('--no-radar-on',action='store_true',help='Subscribe only, without the native sensor ON command')
    args=parser.parse_args()
    if args.seconds is not None and not 0<args.seconds<=3600:parser.error('invalid seconds')
    cfg=json.loads((ROOT/'config/native_lidar.json').read_text())
    run=ROOT/'logs'/('native_lidar_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    run.mkdir(parents=True,exist_ok=False)
    env=dict(os.environ,ROS_MASTER_URI='http://127.0.0.1:11311',ROS_IP='127.0.0.1',
        PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1',CYCLONEDDS_HOME=cfg['cyclonedds_home'],
        LD_LIBRARY_PATH=cfg['cyclonedds_home']+'/lib',DISPLAY=cfg['display'],XAUTHORITY=str(Path.home()/'.Xauthority'))
    for k in ('ROS_HOSTNAME','PYTHONHOME','PYTHONPATH'):env.pop(k,None)
    children=[];streams=[];commands=[];stop=False
    def spawn(name,command):
        cmd=['/bin/bash','-c','source /opt/ros/noetic/setup.bash; exec "$@"','go2-native',*command]
        f=(run/(name+'.log')).open('w');streams.append(f)
        child=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        children.append(child);commands.append(dict(name=name,pid=child.pid,command=cmd))
        return child
    def alive():
        try:return xmlrpc.client.ServerProxy(env['ROS_MASTER_URI']).getPid('/native_view_launcher')[0]==1
        except (OSError,xmlrpc.client.Error):return False
    def stopped(*_):
        nonlocal stop
        stop=True
    signal.signal(signal.SIGINT,stopped);signal.signal(signal.SIGTERM,stopped)
    code=0
    try:
        if not alive():
            master=spawn('roscore',['roscore']);deadline=time.monotonic()+8
            while not alive():
                if stop or master.poll() is not None or time.monotonic()>deadline:raise RuntimeError('ROS master failed')
                time.sleep(.2)
        bridge=spawn('bridge',[sys.executable,str(ROOT/'native/bridge.py'),'--output',str(run),
            *(['--voxel'] if args.voxel else []),*(['--no-radar-on'] if args.no_radar_on else [])])
        scan=spawn('deskewed_bridge',[sys.executable,str(ROOT/'native/deskewed_bridge.py'),'--output',str(run)])
        rolling=spawn('rolling',[sys.executable,str(ROOT/'native/rolling_node.py'),'--output',str(run)]) if args.rolling else None
        view='native_voxel.rviz' if args.voxel else 'native_rolling.rviz' if args.rolling else 'native_lidar.rviz'
        if not args.no_rviz:spawn('rviz',['rviz','-d',str(ROOT/'config'/view)])
        revision=subprocess.run(['git','rev-parse','HEAD'],cwd=ROOT,capture_output=True,text=True).stdout.strip()
        (run/'metadata.json').write_text(json.dumps(dict(source=str(ROOT),commit=revision,sdk=str(ROOT/'vendor/unitree_sdk2_python'),
            sha256={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in
                    ('native/runner.py','native/bridge.py','native/deskewed_bridge.py','native/pointcloud.py')},
            settings=cfg,rolling_preview=args.rolling,voxel_preview=args.voxel,
            radar_on_requested=cfg['radar_on'] and not args.no_radar_on,
            commands=commands,motion_commands_sent=0),indent=2))
        print('SOURCE',ROOT,'LOG',run,flush=True)
        start=time.monotonic()
        while not stop and (args.seconds is None or time.monotonic()-start<args.seconds):
            if bridge.poll() is not None:raise RuntimeError('Bridge exited. See '+str(run/'bridge.log'))
            if scan.poll() is not None:raise RuntimeError('Deskewed bridge exited. See '+str(run/'deskewed_bridge.log'))
            if rolling is not None and rolling.poll() is not None:raise RuntimeError('Rolling map exited. See '+str(run/'rolling.log'))
            time.sleep(.2)
    except Exception:
        code=1
        raise
    finally:
        for child in reversed(children):
            if child.poll() is None:os.killpg(child.pid,signal.SIGTERM)
        for child in children:
            try:child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGKILL);child.wait()
        for f in streams:f.close()
        if args.voxel:
            from native.voxel_audit import summarize
            (run/'voxel_report.json').write_text(json.dumps(summarize(run),indent=2))
        (run/'exit.json').write_text(json.dumps(dict(exit_code=code,time=datetime.datetime.now().isoformat())))
    return code
if __name__=='__main__':raise SystemExit(main())
