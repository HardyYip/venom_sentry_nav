"""Read-only audit for the navigation side of Nero #44. Does not open any IPC."""
import argparse, json, time, math, statistics
from pathlib import Path
import yaml
from nav44 import Monitor, wrap

def geometry(mount,nero):
    feedback=nero['sentry_gimbal_feedback']
    ipc=nero['ipc']
    yaw=mount['yaw_feedback']
    offset=feedback.get('radar_yaw_offset_rad')
    if offset is None or not math.isfinite(offset):
        raise ValueError('no valid Nero offset')
    if not ipc['enabled'] or ipc['socket_path']!=mount['nav44']['socket']:
        raise ValueError('incompatible IPC config')
    if not 0 < ipc['cmd_vel_timeout_ms'] <= 200:
        raise ValueError('check Nero command timeout')
    if yaw['encoder_sign']!=1 or yaw['encoder_zero_rad']!=0:
        raise ValueError('joint convention not validated')
    cad=math.radians(mount['rpy_deg'][2])
    shift=wrap(cad-offset)
    chosen=float(mount['nav44']['radar_in_base_at_joint_zero_rad'])
    # Legacy chassis output was a half-turn in the horizontal plane.
    residual=wrap(offset-chosen-math.pi)
    return dict(nero_offset_rad=offset,cad_yaw_deg=math.degrees(cad),
        difference_deg=math.degrees(shift),big_axis_zero=feedback['big']['zero_rad'],
        big_axis_direction=feedback['big']['direction'],
        nero_default_frame=ipc.get('cmd_vel_frame'),packet_frame=mount['nav44'].get('velocity_frame','chassis'),
        feedback_source=mount['nav44'].get('feedback_source','monitor'),
        offset_confirmed=mount['nav44']['calibration_verified'],
        navigation_offset_rad=chosen,legacy_xy_residual_deg=math.degrees(residual),
        cad_residual_deg=math.degrees(wrap(chosen-cad)))

def stats(samples):
    dt=[(b-a)/1e6 for a,b in zip(samples,samples[1:])]
    if not dt:return dict(samples=len(samples),usable=False)
    return dict(samples=len(samples),period_median_ms=statistics.median(dt),
                largest_gap_ms=max(dt),gaps_over_150ms=sum(x>150 for x in dt),
                intervals_nonpositive=sum(x<=0 for x in dt))

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--sentry',type=Path,required=True)
    parser.add_argument('--mount',type=Path,default=Path(__file__).with_name('mount.yaml'))
    parser.add_argument('--runtime',type=Path)
    parser.add_argument('--seconds',type=float,default=15.)
    args=parser.parse_args()
    result=geometry(yaml.safe_load(args.mount.read_text()),yaml.safe_load(args.sentry.read_text()))
    if args.runtime:
        reader=Monitor(args.runtime)
        samples=[]
        errors=0
        until=time.monotonic()+args.seconds
        while time.monotonic()<until:
            try:
                value=reader.read(time.time_ns())
                if value:samples.append(value[0])
            except (OSError,ValueError,KeyError,TypeError,OverflowError):
                errors+=1
            time.sleep(.01)
        result.update(monitor_feedback=stats(samples),read_errors=errors)
    print(json.dumps(result,indent=2,allow_nan=False))
    if args.runtime and (len(samples)<2 or max(b-a for a,b in zip(samples,samples[1:]))>150000000):
        raise SystemExit(2)

if __name__=='__main__':main()

