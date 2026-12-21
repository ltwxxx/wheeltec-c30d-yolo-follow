"""Read-only WSL benchmarks. Save timings and counts, never camera frames."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import time

from gpu_passage import ENGINE, MODEL, ROBOT, infer, request


def p95(values):
    return round(sorted(values)[math.ceil(.95 * len(values)) - 1], 2) if values else None


def record_session(count):
    """Observe an already running, observation-only session via the operator interface."""
    start = time.monotonic()
    first = request(ROBOT+'/status')['passage']
    if not first['session_id'] or first['execute']:
        raise RuntimeError('请先开始只观察会话')
    timings = []
    failures = 0
    actions = Counter()
    previous = first['latency']
    while len(timings) < count and time.monotonic()-start < count*3+10:
        time.sleep(.2)
        try:
            state = request(ROBOT+'/status', timeout=1)
        except OSError:
            failures += 1
            continue
        p = state['passage']
        if p['session_id'] != first['session_id'] or p['execute']:
            raise RuntimeError('只观察会话中断')
        sent = state['actuator']['sent']
        if sent['forward_mps'] or sent['turn_rad_s']:
            raise RuntimeError('观测到非零底盘指令')
        latest = p['latency']
        if latest and latest != previous:
            previous = latest
            if '推理失败' in p['reason']:
                failures += 1
                continue
            timings.append(dict(latest, reply_ms=p.get('reply_ms')))
            actions[p['suggestion']] += 1
    warm = timings[1:]
    return dict(model=MODEL, engine=request(ENGINE+'/props')['build_info'], mode='live_observe_only',
                count=len(timings), warm_samples=len(warm), errors=failures, actions=actions,
                elapsed_s=round(time.monotonic()-start, 2), all_sampled_commands_zero=True,
                p95_ms={key:p95([t[key] for t in warm if t.get(key) is not None])
                        for key in ('fetch_ms','infer_ms','reply_ms','total_ms')})


def run(mode, count, expected=None):
    start = time.monotonic()
    seen, errors, actions = set(), Counter(), Counter()
    fetch, ages, model, roundtrip, fps, control = [], [], [], [], [], []
    good = valid = slots = 0
    for i in range(count):
        if mode == 'network':
            due = start + i * .5
            if time.monotonic() - due > .5:
                errors['missed_slot'] += 1
                continue
            time.sleep(max(0, due-time.monotonic()))
        tick = time.monotonic()
        slots += 1
        try:
            f = request(ROBOT+'/passage/observation', timeout=.45)
            elapsed = (time.monotonic()-tick)*1000
            fetch.append(elapsed)
            age = f['image_age_ms'] + elapsed
            ages.append(age)
            if f['observation_id'] in seen:
                errors['duplicate'] += 1
                continue
            seen.add(f['observation_id'])
            if f['sectors'] and 0 <= f['captured_at'] - f['scan_at'] + age/1000 <= .25:
                good += 1
            if mode == 'model':
                if not f['sectors']:
                    errors['missing_scan'] += 1
                    continue
                f['task'] = '按雷达净距通行，前方空旷就缓慢前进，遇到阻挡朝有空间的一侧转。'
                before = time.monotonic()
                action = infer(f)
                end = time.monotonic()
                inference = (end-before)*1000
                total = age + (end-before)*1000
                if valid:
                    model.append(inference)
                    roundtrip.append(total)
                actions[action] += 1
                valid += 1
                time.sleep(max(0, 1-(end-tick)))
            elif i % 20 == 0:
                state = request(ROBOT+'/status')
                fps.append(state['performance']['fps'])
                control.append(state['performance']['latency_p95_ms'])
        except (OSError, ValueError, KeyError) as exc:
            errors[type(exc).__name__] += 1
    result = dict(mode=mode, attempts=count, slots=slots, duration_s=round(time.monotonic()-start, 2),
                  unique_frames=len(seen), fresh_pairs=good, errors=errors, fetch_p95_ms=p95(fetch),
                  conservative_image_age_p95_ms=p95(ages), measured_on=time.strftime('%Y-%m-%d %H:%M:%S %z'))
    if mode == 'model':
        result.update(model=MODEL, valid_decisions=valid, actions=actions, warm_inference_p95_ms=p95(model),
                      warm_capture_to_pc_result_p95_ms=p95(roundtrip), labelled_scenes=expected is not None,
                      expected=expected, correct=actions[expected] if expected else None,
                      incorrect_motion_when_stop=valid-actions['stop'] if expected=='stop' else None,
                      inference_engine=request(ENGINE+'/props')['build_info'])
    else:
        result.update(sampled_min_detector_fps=min(fps, default=None),
                      max_reported_control_p95_ms=max((n for n in control if n is not None), default=None))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('network', 'model', 'session'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--expected', choices=('stop', 'left', 'right', 'forward'),
                        help='Operator-confirmed action for the entire stationary scene')
    parser.add_argument('--count', type=int)
    args = parser.parse_args()
    result = (record_session(args.count or 101) if args.mode == 'session' else
              run(args.mode, args.count or (1200 if args.mode == 'network' else 101), args.expected))
    args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
    print(json.dumps(result, ensure_ascii=False))
