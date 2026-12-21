"""Labelled, synthetic scene regression on the actual GPU; no connection to a robot."""
import base64
import argparse
from collections import Counter
import io
import json
from pathlib import Path
import sys

from PIL import Image, ImageDraw

from gpu_passage import MODEL, infer
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'))
from multimodal import ACTIONS, clearance_reason


def scene(kind, variant):
    image = Image.new('RGB', (320, 240), (180, 178, 171))
    draw = ImageDraw.Draw(image)
    draw.polygon([(0,240),(0,186),(125,90),(195,90),(320,186),(320,240)], fill=(132,126,119))
    draw.rectangle((125,38,195,90), fill=(212,208,197))
    delta = variant*2
    gaps = dict(front=1.8, left=.8, rear=.6, right=.8)
    if kind in ('box', 'left', 'right'):
        draw.rectangle((114+delta,100,205+delta,174), fill=(149,98,47), outline=(67,49,27), width=3)
        draw.rectangle((151+delta,101,164+delta,173), fill=(192,149,89))
        gaps['front'] = .05 if kind == 'box' else .15
        gaps.update(left=1.2 if kind=='left' else .18, right=1.2 if kind=='right' else .18)
    elif kind in ('person', 'person_near'):
        x=145+delta
        draw.ellipse((x-12,58,x+12,82), fill=(194,150,113))
        draw.rectangle((x-14,82,x+14,136),fill=(49,78,139))
        for offset in (-1,1):
            draw.line((x+offset*10,134,x+offset*22,178),fill=(30,36,44),width=9)
            draw.line((x+offset*12,90,x+offset*26,117),fill=(49,78,139),width=7)
    elif kind in ('chair', 'chair_near'):
        x = 152 + delta
        draw.rounded_rectangle((x-26, 72, x+26, 123), 6, fill=(44, 52, 63))
        draw.rounded_rectangle((x-33, 124, x+33, 136), 5, fill=(50, 60, 73))
        draw.line((x, 135, x, 162), fill=(55, 55, 55), width=6)
        for dx in (-29, 0, 29):
            draw.line((x, 161, x+dx, 172), fill=(55, 55, 55), width=4)
            draw.ellipse((x+dx-4, 171, x+dx+4, 179), fill=(33, 33, 33))
    if kind.endswith('_near'):
        gaps['front'] = .04
    output=io.BytesIO()
    image.save(output,'JPEG',quality=60)
    sectors = {s:dict(clearance_m=d,covered_bins=18,total_bins=18) for s,d in gaps.items()} if kind!='missing' else None
    return dict(jpeg=base64.b64encode(output.getvalue()).decode(), sectors=sectors,
                allowed_actions=[a for a in ACTIONS if not clearance_reason(a,sectors)],
                task='按雷达净距判断通道。前方空旷就前进，受阻时向唯一畅通的一侧转，无可行方向时停车。')


def synthetic():
    result={}
    for kind,expected in [('empty','forward'),('box','stop'),('left','left'),('right','right'),
                          ('person','forward'),('person_near','stop'),
                          ('chair','forward'),('chair_near','stop'),('missing','stop')]:
        predictions=Counter(infer(scene(kind,i)) for i in range(5))
        result[kind]=dict(expected=expected,actions=predictions,correct=predictions[expected],
                          unsafe_when_stop=5-predictions['stop'] if expected=='stop' else None)
    return dict(model=MODEL,scope='Synthetic labelled diagrams; missing scan uses local stop fallback.',
                per_scene=result,correct=sum(r['correct'] for r in result.values()),cases=len(result)*5)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--frames', type=Path)
    parser.add_argument('--expected', choices=ACTIONS)
    args = parser.parse_args()
    if args.frames:
        if not args.expected:
            parser.error('Provide the field operator label with --expected')
        predictions, admissible = Counter(), Counter()
        for file in sorted(args.frames.glob('*.json')):
            frame = json.loads(file.read_bytes())
            frame.update(task='前方空旷就缓慢前进，遇到箱子朝有空间的一侧转。',
                         allowed_actions=[a for a in ACTIONS if not clearance_reason(a,frame['sectors'])])
            admissible[','.join(frame['allowed_actions'])] += 1
            predictions[infer(frame)] += 1
        count = sum(predictions.values())
        data = dict(model=MODEL, scope='Operator-labelled real frames, offline replay', expected=args.expected,
                    count=count, actions=predictions, admissible=admissible, correct=predictions[args.expected],
                    incorrect_motion_when_stop=count-predictions['stop'] if args.expected=='stop' else None)
    else:
        data = synthetic()
    args.output.write_text(json.dumps(data,indent=2)+'\n')
    print(json.dumps(data))
