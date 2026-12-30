from pathlib import Path
import time,os,signal,subprocess as sp,shlex,json,yaml
w=Path.cwd();home=Path.home(); jobs=[]
def shutdown(*args):raise SystemExit
signal.signal(signal.SIGTERM,shutdown)
def start(name,args,cwd=w):
 print('start',name,flush=True)
 with open(name+'.log','w') as log:
  p=sp.Popen(args,cwd=cwd,stdout=log,stderr=sp.STDOUT,start_new_session=True)
 jobs.append((name,p));Path(name+'.pid').write_text(str(p.pid))
def check():
 for n,p in jobs:
  if p.poll()!=None:raise RuntimeError(n+' exited')
def pause(t):
 end=time.monotonic()+t
 while time.monotonic()<end:check();time.sleep(.2)
assert not sp.run(['pgrep','-x','Nero|livox_ros_drive|pointlio_mappin|controller_serv|bt_navigator']).returncode==0
nero_dir=Path(os.environ.get('NERO_RELEASE_DIR', str(home/'nero-monitor/releases/chassis-fb-trial')))
src=yaml.safe_load((nero_dir/'config/sentry.yaml').read_text())
fb=src['sentry_gimbal_feedback'];big=fb['big']
assert (fb['radar_yaw_offset_rad'],big['zero_rad'],big['direction'],big['position_max_rad'],big['can']['id'])==(-1.35254984,.129510948,1,12.5,36)
assert src['ipc']['cmd_vel_frame']=='chassis'
cfg=yaml.safe_load(Path('stack/mount.yaml').read_text())
cfg['nav44'].update(
 supervised_idle_axis=True,
 runtime_json=str(w/'monitor/runtime.json'),
 socket=str(w/'nav.sock'),
 calibration_verified=True,
 monitor_timing_verified=True,
)
cfg.setdefault('yaw_feedback',{})['time_offset_s']=float(os.environ.get('RMUL_YAW_TIME_OFFSET_S','0.0'))
Path('mount-live.yaml').write_text(yaml.safe_dump(cfg))
sp.run(['python3',str(w/'stack/make_nav_params.py'),'--predict','--evidence','--mount',str(w/'mount-live.yaml'),str(w/'nav07.base.yaml')],check=True)
sp.run(['python3',str(w/'stack/make_c072_recovery_candidate.py'),str(w/'nav07.base.yaml'),str(w/'nav07.yaml'),str(w/'stack/navigate_evidence_recovery.xml'),'--stationary-braking-bound'],check=True)
try:
 for name,prefix in [('driver','"$D"'),('lio','"$L"')]:
  line=next(l for l in Path('../sensors.sh').read_text().splitlines() if l.startswith('timeout ') and prefix in l)
  args=shlex.split(os.path.expandvars(line[line.index(prefix):].split(' >')[0]))
  # Default to Point-LIO estimator deskew to avoid imu_endpoint tail-gap scan skips.
  if name=='lio' and os.environ.get('RMUL_LIO_ESTIMATOR','1')=='1':
   key='publish.deskew_method:='
   if not any(a.startswith(key) for a in args):
    raise RuntimeError('missing Point-LIO deskew parameter in sensors.sh')
   args=[key+'estimator' if a.startswith(key) else a for a in args]
  start(name,args);pause(5 if name=='driver' else 15)
 script=home/'rmul-single-mid-20261218/releases/r28-view-0laAcA/r31/stack/check_lio_static.py'
 r=sp.check_output(['python3',script,'--seconds','4'],timeout=20)
 Path('pose.json').write_bytes(r)
 pose=json.loads(r)['stationary_pose'];print(pose,flush=True)
 assert pose['max_translation_from_first_m']<.08 and pose['max_rotation_from_first_deg']<5
 check()
 start('nero',['./build/Nero','--config','config/sentry.yaml','--monitor-dir',str(w/'monitor'),'--ipc-socket',str(w/'nav.sock')],nero_dir)
 pause(3)
 m=json.loads(Path('monitor/runtime.json').read_text())
 assert m['ipc_running'] and m['control_enabled'] and not m['mock_can'] and not any(m['target_chassis_'+k] for k in ('vx','vy','wz'))
 start('adapter',['python3','-Bu','state_adapter.py','--arm','--lio-deskew','--evidence-required','--mount',str(w/'mount-live.yaml')],w/'stack')
 pause(4)
 assert 'manual_stop' in Path('adapter.log').read_text()
 start('nav',['ros2','launch',str(w/'stack/navigation_c072_recovery.launch.py'),'params:='+str(w/'nav07.yaml'),'evidence_source:=evidence_source.py'])
 while True:pause(2)
finally:
 # Stop only processes created in this session. Signal all immediately
 # so navigation shutdown cannot delay the Nero stop on shutdown.
 for n,p in reversed(jobs):
  if p.poll() is None:
   try:os.killpg(p.pid,signal.SIGINT)
   except ProcessLookupError:pass
 for n,p in reversed(jobs):
  if p.poll() is None:
   try:p.wait(6)
   except sp.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM)
