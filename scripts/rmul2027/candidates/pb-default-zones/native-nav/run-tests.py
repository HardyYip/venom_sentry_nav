"""Run the independent referee/zone simulation cases and retain acceptance evidence."""
import json
from pathlib import Path
import subprocess
import sys


root = Path(__file__).resolve().parent
expectations = {
    'central-capture': 'zone_captured',
    'red-highland': 'zone_captured',
    'blue-highland': 'zone_captured',
    'referee-loss': 'protected_stop',
    'match-finished': 'protected_stop',
    'rfid-missing': 'capture_unconfirmed',
}


def check(folder, name, exit_code):
    report = {'case': name, 'exit': exit_code, 'passed': False}
    if not (folder/'navigation-result.json').is_file():
        return report
    report.update(json.loads((folder/'navigation-result.json').read_text()))
    trace = [json.loads(line) for line in (folder/'trace.jsonl').read_text().splitlines()]
    events = {event['event']: event for event in trace}
    expected = expectations[name]
    passed = exit_code == 0 and report['error'] is None and report['contacts'] == 0 and expected in events
    if expected == 'zone_blocked':
        passed = passed and 'zone_goal_sent' not in events and report['odom_peak'] == 0
    else:
        waiting = events.get('referee_received', {})
        started = events.get('zone_goal_sent', {})
        running = events.get('match_running', {})
        passed = (passed and waiting.get('phase') == 0 and bool(started) and bool(running)
                  and waiting['time'] < running['time'] <= started['time'] and report['stop_seconds'] >= 1.)
        if expected == 'protected_stop':
            reason = 'referee_stale' if name=='referee-loss' else 'not_running'
            stopped = events.get(expected,{})
            passed = (passed and stopped.get('reason') == reason and stopped.get('action_status') == 5
                      and 'zone_captured' not in events and report['odom_peak'] > .03)
        else:
            arrived = events.get('zone_arrived', {})
            passed = passed and bool(arrived) and report['distance_to_goal'] <= .12
            if expected == 'zone_captured':
                rfid = events.get('rfid_confirmed', {})
                passed = passed and bool(rfid) and arrived['time'] < rfid['time'] <= events[expected]['time']
            else:
                passed = passed and 'rfid_confirmed' not in events and 'zone_captured' not in events
    nav_input = json.loads((folder/'navigation.json').read_text())
    ticks = [e for e in trace if e['event'] == 'pb_tree_output']
    goal_events = [e for e in trace if e['event'] == 'zone_goal_sent']
    passed = (passed and not {'goal', 'zone', 'goals'}.intersection(nav_input)
              and len(goal_events) == 1 and goal_events[0]['source'] == 'rmul_2025'
              and goal_events[0]['goal_map'] == [4.8, -3.0]
              and len(ticks) >= 2 and ticks[0]['phase'] == 0 and ticks[0]['pose'] is None
              and ticks[1]['phase'] == 4 and ticks[1]['pose'] == [4.8, -3.0, 0.]
              and ticks[1]['time'] <= goal_events[0]['time'])
    report['tree_outputs'] = ticks
    report['passed'] = bool(passed)
    report['expected'] = expected
    report['observed_events'] = list(events)
    return report


def main():
    run = sys.argv[1]
    if not run.replace('-','').isalnum():
        return 2
    names = sys.argv[2:] or list(expectations)
    if len(set(names))!=len(names) or any(name not in expectations for name in names):
        return 2
    out = root/run
    out.mkdir()
    results = []
    for name in names:
        with (out/(name+'.log')).open('w') as log:
            proc = subprocess.run([str(root/'isolated.bash'),'bash','/trial/run-case.bash',name,run],
                                  stdout=log,stderr=subprocess.STDOUT)
        result = check(out/name,name,proc.returncode)
        results.append(result)
        (out/'summary.json').write_text(json.dumps(
            {'requested':len(names), 'finished':len(results), 'passed':sum(r['passed'] for r in results),
             'results':results},indent=2)+'\n')
        print(name, result['passed'], result.get('error'), flush=True)
    return int(not all(r['passed'] for r in results))


if __name__ == '__main__':
    sys.exit(main())
