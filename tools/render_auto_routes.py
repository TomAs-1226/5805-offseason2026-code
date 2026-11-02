#!/usr/bin/env python3
"""Render the Java-exported auto catalog as an offline viewer and optional PNG overviews.

Run SweepPathsTest first, then:
python tools/render_auto_routes.py --catalog build/autos/catalog.json --output build/autos/routes
The viewer is self-contained. PNG export uses matplotlib when installed on the development laptop.
"""
import argparse
import json
from pathlib import Path


HTML = r'''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Numbers autonomous routes</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#10141b;color:#e9eef5;font:16px/1.5 system-ui,sans-serif}
main{max-width:1200px;margin:auto;padding:24px}h1{font-size:28px;margin:0}p{color:#b9c5d5}
.controls{display:flex;flex-wrap:wrap;gap:18px;margin:20px 0}label{display:flex;gap:10px;align-items:center}
select{font:inherit;color:inherit;background:#1c2532;border:1px solid #64748b;padding:7px 12px;border-radius:6px}
svg{display:block;background:#1b2431;border:1px solid #64748b;border-radius:8px;width:100%;height:auto}
.panel{border:1px solid #455568;border-radius:8px;padding:16px;margin:18px 0}.legend{display:flex;flex-wrap:wrap;gap:12px}
.legend button{font:inherit;background:#1c2532;color:inherit;border:1px solid #64748b;padding:6px 10px;border-radius:4px;cursor:pointer}
.legend button[aria-pressed=true]{background:#344256}.details{white-space:pre-wrap;font:14px/1.6 ui-monospace,monospace}
.small{font-size:13px;color:#b9c5d5}summary{cursor:pointer}footer{font-size:13px;color:#b9c5d5}
</style><main><h1>5805 · Autonomous routes</h1>
<p>Authored Java waypoints. Turns are rounded by the follower; these lines are not recorded robot motion.</p>
<div class="controls"><label>Auto <select id="auto"></select></label><label>Alliance <select id="alliance"><option>Blue</option><option>Red</option></select></label></div>
<div id="notes" class="panel"></div><svg id="field" role="img" aria-label="Selected autonomous route"></svg>
<div id="legs" class="legend panel"></div><div id="detail" class="details panel"></div>
<details class="panel"><summary>Command phases and route conditions</summary><pre id="phases" class="details"></pre></details>
<footer>Coordinates are meters, robot FRONT heading in degrees. Trench gates require tuck/heading. Deployed bump gates align position while yaw corrects.
Shot markers mean the command may request a shot; normal readiness still controls feeding.
Trench disruptors use the matching one-pass starting mark. The second sweep may be skipped after delays.
Physical ball capture, jam clearance, bump traction and shot accuracy require a robot check.
<div id="version"></div></footer></main>
<script id="catalog" type="application/json">__CATALOG__</script>
<script>
const data=JSON.parse(document.querySelector('#catalog').textContent), A=document.querySelector('#auto'),
side=document.querySelector('#alliance'), chart=document.querySelector('#field'), colors=['#5dbbff','#ffba62','#a1e5a1','#d9a1ff','#ffc2cd','#77e7db'];
for(const a of data.autos){let o=document.createElement('option');o.textContent=a.name;A.append(o)}
let chosen=-1;
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
function draw(){
 const auto=data.autos[A.selectedIndex], red=side.value==='Red', paths=auto.paths||[], relative=paths.some(p=>p.relativePoints),
 L=Number(data.field.lengthM),W=Number(data.field.widthM), pointsOf=p=>relative?(p.relativePoints||[]):(red?p.redPoints:p.bluePoints)||[],
 width=relative?3:L,height=relative?2:W, scale=1000/width, ox=50,oy=45,
 xy=q=>[ox+q.x*scale,oy+(relative?1-q.y:height-q.y)*scale],
 pos=(x,y)=>[ox+x*scale,oy+(height-y)*scale];
 chart.setAttribute('viewBox',`0 0 ${width*scale+100} ${height*scale+90}`);
 let svg='', caveats=Array.isArray(auto.caveats)?auto.caveats.join(' '):(auto.caveats||'');
 if(!relative){
  svg+=`<rect x="${ox}" y="${oy}" width="${width*scale}" height="${height*scale}" fill="#1b2431" stroke="#a3b2c3" stroke-width="2"/>`;
  for(let x=0;x<=L;x++){let a=pos(x,0),b=pos(x,W);svg+=`<path d="M${a} L${b}" stroke="#334156" stroke-width=".8"/>`}
  for(let y=0;y<=W;y++){let a=pos(0,y),b=pos(L,y);svg+=`<path d="M${a} L${b}" stroke="#334156" stroke-width=".8"/>`}
  let mid=pos(L/2,W),low=pos(L/2,0);svg+=`<path d="M${mid} L${low}" stroke="#b7c0cc" stroke-dasharray="7 5" stroke-width="1.5"/>`;
  for(const x of [4.6256321,L-4.6256321]){
   let [px,py]=pos(x-.5969,W/2+.5969);svg+=`<rect x="${px}" y="${py}" width="${1.1938*scale}" height="${1.1938*scale}" fill="#816629" stroke="#dfbd5b"/>`;
   const g=data.schematicGeometry, lower=g.trenchWidthM+g.barrierWidthM+g.bumpWidthM/2;
   for(const cy of [lower,W-lower]){let[p,q]=pos(x-g.bumpHalfLengthM,cy+g.bumpWidthM/2);svg+=`<rect x="${p}" y="${q}" width="${2*g.bumpHalfLengthM*scale}" height="${g.bumpWidthM*scale}" fill="#8b6d46" fill-opacity=".3"/>`}
   for(const cy of [.621538,W-.621538]){let[p,q]=pos(x-.5969,cy+.621538);svg+=`<rect x="${p}" y="${q}" width="${1.1938*scale}" height="${1.243076*scale}" fill="#40576c" fill-opacity=".7"/>`}
  }
  for(const b of data.schematicGeometry.obstaclesBlue){for(const r of [b,{x0:L-b.x1,x1:L-b.x0,y0:W-b.y1,y1:W-b.y0}]){let[x,y]=pos(r.x0,r.y1);svg+=`<rect x="${x}" y="${y}" width="${(r.x1-r.x0)*scale}" height="${(r.y1-r.y0)*scale}" fill="#816629" stroke="#b79b57"/>`}}
  const f=data.schematicGeometry.fuelBlue;let[fx,fy]=pos(f.x0,f.y1);svg+=`<rect x="${fx}" y="${fy}" width="${(f.x1-f.x0)*scale}" height="${(f.y1-f.y0)*scale}" fill="#d9ba4a" fill-opacity=".10" stroke="#d9ba4a" stroke-dasharray="4 4"/>`;
  svg+=`<text x="50" y="25" fill="#5dbbff" font-size="16">Blue wall</text><text x="${L*scale+50}" y="25" fill="#ff8383" font-size="16" text-anchor="end">Red wall</text>`;
 } else svg+=`<text x="50" y="25" fill="#d3e0ef" font-size="16">Robot-relative example: +X is the physical front</text>`;
 paths.forEach((p,i)=>{
  let pts=pointsOf(p);if(!pts.length)return;let d=pts.map((q,j)=>`${j?'L':'M'}${xy(q)}`).join(' '), color=colors[i%colors.length], opacity=chosen<0||chosen===i?1:.18;
  svg+=`<path d="${d}" fill="none" stroke="${color}" stroke-width="${chosen===i?5:3}" opacity="${opacity}"/>`;
  pts.forEach((q,j)=>{let[x,y]=xy(q);svg+=`<circle cx="${x}" cy="${y}" r="3" fill="${color}" opacity="${opacity}"/>`;
   if(q.tuckGateRadiusM>0)svg+=`<circle cx="${x}" cy="${y}" r="8" fill="none" stroke="${color}" stroke-width="1.5" stroke-dasharray="3 2" opacity="${opacity}"/>`;
   if((chosen===i||chosen<0)&&j===0)svg+=`<text x="${x+8}" y="${y-8}" fill="${color}" font-size="14">${i+1}</text>`;
  });
 });
 let start=relative?{x:0,y:0,headingDeg:0}:red?auto.startRed:auto.startBlue;
 if(start){let[x,y]=xy(start), ang=-(start.headingDeg||0)*Math.PI/180,ex=x+22*Math.cos(ang),ey=y+22*Math.sin(ang);
  svg+=`<circle cx="${x}" cy="${y}" r="8" fill="#fff" stroke="#10141b" stroke-width="2"/><path d="M${x} ${y} L${ex} ${ey}" stroke="#fff" stroke-width="3"/><text x="${x+12}" y="${y+22}" fill="#fff" font-size="14">START · front arrow</text>`;
 } else if(!paths.length)svg+=`<text x="${width*scale/2+50}" y="${height*scale/2+45}" fill="#e9eef5" text-anchor="middle" font-size="22">No authored drive motion</text>`;
 chart.innerHTML=svg;
 const mark=start&&!relative?`Robot center: (${start.x.toFixed(3)}, ${start.y.toFixed(3)}) m; front ${start.headingDeg.toFixed(0)}°.`:relative?'Actual field position is defined by placement. No absolute route.':'No fixed field starting mark.';
 document.querySelector('#notes').textContent=mark+' '+caveats;
 const legs=document.querySelector('#legs');legs.replaceChildren();
 paths.forEach((p,i)=>{let b=document.createElement('button');b.textContent=`${i+1}. ${p.label}`;b.style.borderColor=colors[i%colors.length];b.setAttribute('aria-pressed',String(chosen===i));b.onclick=()=>{chosen=chosen===i?-1:i;draw()};legs.append(b)});
 document.querySelector('#detail').textContent=paths.filter((p,i)=>chosen<0||chosen===i).map((p,i)=>{
  const pts=pointsOf(p), actual=paths.indexOf(p)+1;
  return `${actual}. ${p.label}\n${p.conditional?'Conditional: '+p.conditional+'\n':''}Intake at leg start: ${p.intakeAtStart??'see command phases'}; request: ${p.request??'none'} at waypoint ${p.requestAtPoint??'none'}; shoot starts at waypoint ${p.shootFromPoint??'none'}.\n`+
   pts.map((q,j)=>`  ${j}: (${q.x.toFixed(3)}, ${q.y.toFixed(3)})  front ${q.headingDeg.toFixed(1)}°  ${typeof q.maxSpeedMps==='number'?'cap '+q.maxSpeedMps.toFixed(2)+' m/s':'existing driveToPose limits'}${q.tuckGateRadiusM>0?(p.bumpMode==='DEPLOYED'&&q.tuckGateRadiusM<=.15?'  POSITION CHECKPOINT (INTAKE OUT)':'  ALIGNMENT/TUCK CHECKPOINT'):''}`).join('\n');
 }).join('\n\n')||caveats;
 document.querySelector('#phases').textContent=JSON.stringify(auto.phases||[],null,2);
 document.querySelector('#version').textContent='Java export: '+(data.commit||data.sourceCommit||'see Build Verification.json')+'. Field obstacles are a schematic of the welded layout.';
}
A.onchange=()=>{chosen=-1;draw()};side.onchange=draw;draw();
</script></html>'''


def overview(catalog, red, target):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
    except ImportError:
        return False
    autos = catalog['autos']
    rows = (len(autos) + 2) // 3
    fig, axes = plt.subplots(rows, 3, squeeze=False, figsize=(18, rows * 3.7), facecolor='#10141b')
    for ax in list(axes.flat)[len(autos):]:
        ax.set_visible(False)
    colors = ['#5dbbff', '#ffba62', '#a1e5a1', '#d9a1ff', '#ffc2cd', '#77e7db']
    length, width = catalog['field']['lengthM'], catalog['field']['widthM']
    for ax, auto in zip(axes.flat, autos):
        ax.set_facecolor('#1b2431')
        ax.tick_params(colors='#a7b8cd', labelsize=7)
        for spine in ax.spines.values():
            spine.set_color('#64748b')
        paths = auto.get('paths', [])
        relative = any('relativePoints' in p for p in paths)
        if relative:
            ax.set_xlim(-.3, 2)
            ax.set_ylim(-.7, .7)
            ax.text(.5, -.5, 'Relative: +X = physical front', color='#b9c5d5', fontsize=8)
        else:
            ax.set_xlim(0, length)
            ax.set_ylim(0, width)
            ax.axvline(length/2, color='#a8b4c4', linestyle='--', linewidth=.8)
            for x in (4.6256321, length-4.6256321):
                ax.add_patch(Rectangle((x-.5969, width/2-.5969), 1.1938, 1.1938,
                                       facecolor='#816629', edgecolor='#dfbd5b'))
                g = catalog['schematicGeometry']
                lower = g['trenchWidthM'] + g['barrierWidthM'] + g['bumpWidthM']/2
                for y in (lower, width-lower):
                    ax.add_patch(Rectangle((x-g['bumpHalfLengthM'], y-g['bumpWidthM']/2),
                                           2*g['bumpHalfLengthM'], g['bumpWidthM'],
                                           facecolor='#8b6d46', alpha=.3))
                for y in (0, width-1.243076):
                    ax.add_patch(Rectangle((x-.5969, y), 1.1938, 1.243076,
                                           facecolor='#40576c', alpha=.6))
            for b in catalog['schematicGeometry']['obstaclesBlue']:
                for box in (b, {'x0': length-b['x1'], 'y0': width-b['y1'],
                                'x1': length-b['x0'], 'y1': width-b['y0']}):
                    ax.add_patch(Rectangle((box['x0'], box['y0']), box['x1']-box['x0'],
                                           box['y1']-box['y0'], facecolor='#816629', edgecolor='#b79b57'))
            fuel = catalog['schematicGeometry']['fuelBlue']
            ax.add_patch(Rectangle((fuel['x0'], fuel['y0']), fuel['x1']-fuel['x0'], fuel['y1']-fuel['y0'],
                                   facecolor='#d9ba4a', alpha=.12))
        ax.set_aspect('equal', adjustable='box')
        ax.set_title(auto['name'], color='#e9eef5', fontsize=11, loc='left', pad=8)
        for i, path in enumerate(paths):
            points = path.get('relativePoints', []) if relative else path.get('redPoints' if red else 'bluePoints', [])
            if not points:
                continue
            xs, ys = [p['x'] for p in points], [p['y'] for p in points]
            ax.plot(xs, ys, '-o', color=colors[i % len(colors)], linewidth=1.8, markersize=2.5, alpha=.9)
            ax.annotate(str(i+1), (xs[0], ys[0]), xytext=(5, 5), textcoords='offset points',
                        color=colors[i % len(colors)], fontsize=8)
        start = {'x': 0, 'y': 0, 'headingDeg': 0} if relative else auto.get('startRed' if red else 'startBlue')
        if start:
            import math
            ax.plot(start['x'], start['y'], 'o', color='white', markersize=5)
            ang = math.radians(start['headingDeg'])
            ax.arrow(start['x'], start['y'], .45*math.cos(ang), .45*math.sin(ang),
                     color='white', head_width=.13, length_includes_head=True)
        if not paths:
            ax.text(.5, .5, 'No drive motion', transform=ax.transAxes, ha='center',
                    color='#c4d0df', fontsize=11)
    fig.suptitle(f'5805 · {"Red" if red else "Blue"} alliance · current autonomous catalog',
                 color='#e9eef5', fontsize=18, y=.99)
    fig.text(.03, .025, 'Authored waypoints, not measured motion. White dot/front arrow = start. Numbered colored lines = legs. '
             'Second pass is conditional; center retreat can stop early.', color='#b9c5d5', fontsize=10)
    fig.tight_layout(rect=(.02, .055, .99, .95))
    fig.savefig(target, dpi=130, facecolor=fig.get_facecolor())
    plt.close(fig)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--catalog', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--commit', help='Verified source commit to stamp into the viewer')
    args = parser.parse_args()
    catalog = json.loads(args.catalog.read_text(encoding='utf-8'))
    if args.commit:
        catalog['commit'] = args.commit
    expected = {'Do nothing', 'Center back-and-shoot', 'Left deep 1-pass', 'Right deep 1-pass',
                'Left deep 2-sweep', 'Right deep 2-sweep', 'Left trench disruptor', 'Right trench disruptor'}
    assert {a['name'] for a in catalog['autos']} == expected
    assert len(catalog['autos']) == len(expected), 'Each current route must appear once.'
    assert all('shallow' not in a['name'].lower() for a in catalog['autos'])
    args.output.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(catalog, ensure_ascii=False).replace('<', '\\u003c')
    (args.output/'Auto Routes.html').write_text(HTML.replace('__CATALOG__', payload), encoding='utf-8')
    for red in (False, True):
        overview(catalog, red, args.output/f'Auto Routes {"Red" if red else "Blue"}.png')
    (args.output/'catalog.json').write_text(json.dumps(catalog, indent=2), encoding='utf-8')
    print(f'Offline route viewer and catalog saved to {args.output}')


if __name__ == '__main__':
    main()
