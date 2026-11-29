#!/usr/bin/env python3
"""Local K1 restart audit. One fresh MuJoCo world per fixture; no forced player skills."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import selectors
import signal
import subprocess
import tempfile
import time
from xml.etree import ElementTree as ET

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
SCENES=ROOT/'Config/Scenes'
PLAYS=('goal','kickoff','throw','corner','direct')
# A=active in GC, R=sent off, X=substitute. Physical presence is independent.
ROSTERS={'keeper':('AXXXX',(1,)), 'keeper-red':('ARRRR',(1,)),
         'keeper-ghost-fields':('AAAAX',(1,)), 'duo':('AAXXX',(1,2)), 'duo-far':('AAXXX',(1,2)),
         'solo-field':('XAXXX',(2,)), 'red-keeper':('RAXXX',(2,)),
         'two-fields':('XAAXX',(2,3)), 'ghost-keeper':('AAXXX',(2,))}


def cases():
    for roster in ROSTERS:
        for mirror in (1,-1):yield 'goal',roster,'own',mirror
    for play in (*PLAYS[1:], 'clear'):
        for roster in ('keeper','keeper-red','duo','solo-field','two-fields'):
            for mirror in ((1,-1) if play in ('throw','corner') else (1,)):
                yield play,roster,'own',mirror
    for play in PLAYS:
        for roster in ('keeper','duo'):
            for mirror in ((1,-1) if play in ('goal','throw','corner') else (1,)):
                yield play,roster,'opponent',mirror
    # Inside is 25 cm in front of GK. These outside placements are negative
    # controls for the restricted keeper, and ordinary play when alone.
    for roster in ('duo','keeper'):
        for distance in (35,65):yield 'clear',roster,'own',distance


def scene(path,play,roster,side,mirror):
    attacking=side=='own'; k=1 if attacking else -1
    b={'goal':(6.025*k,1.975*mirror), 'clear':(6.3,0.), 'corner':(-6.975*k,4.475*mirror),
       'throw':(1.*k,4.475*mirror), 'direct':(3.*k,.8*mirror),
       'kickoff':(0.,0.)}[play]
    if play=='clear' and mirror in (35,65):b=(6.025-mirror/100,0.);mirror=1
    doc=ET.parse(SCENES/'K1/GameFast3v3M.ros3');group=doc.find('.//Compound[@name="robots"]');group.clear();group.set('name','robots')
    def body(n,x,y,angle,color):
        obj=ET.SubElement(group,'Body',ref='K1',name='robot'+str(n));ET.SubElement(obj,'Translation',x=f'{x:.4f}m',y=f'{y:.4f}m',z='537mm');ET.SubElement(obj,'Rotation',z=f'{angle:.2f}degree');ET.SubElement(obj,'Set',name='TeamColor',value=color)
    for n in ROSTERS[roster][1]:
        if n==1:x,y=6.55,0.
        elif roster=='duo-far':x,y=-1.4,-2.7*mirror
        elif n==3:x,y=1.2,-1.8*mirror
        elif not attacking:x,y=3.,2.8*mirror
        elif play=='goal':x,y=5.45,1.5*mirror # closer to ball than goalkeeper
        else:x,y=min(6.6,b[0]+1.),b[1]-.65*mirror
        angle=math.degrees(math.atan2(b[1]-y,b[0]-x)) if n!=1 else 180.
        body(n,x,y,angle,'blue' if n==1 else 'red')
    if not attacking:
        # Live designated opponent; if nobody plays, check the whole protected window.
        n=21 if play=='goal' else 22
        x=max(-6.65,b[0]-.9);y=b[1]-.45*mirror;body(n,x,y,math.degrees(math.atan2(b[1]-y,b[0]-x)),'purple' if n==21 else 'white')
    ball=doc.find('.//Body[@ref="ball"]/Translation');ball.set('x',f'{b[0]}m');ball.set('y',f'{b[1]}m');ball.set('z','97mm')
    xml=path/'Restart.ros3';doc.write(xml,encoding='utf-8');xml.with_suffix('.con').write_text('call ../Includes/Fast\nrobot all\nar off\nst on\ndt off\n');return xml,b


def case_id(item):
    play,roster,side,mirror=item
    return f'{play}-{roster}-{side}-'+(f'outside{mirror}' if mirror in (35,65) else 'L' if mirror>0 else 'R')


def run(a,item,output):
    play,roster,side,mirror=item; label=case_id(item);d=output/label;d.mkdir()
    trace=d/'packets.bin';args=[a.trace,a.params,play,side,ROSTERS[roster][0],trace];place,opened,deadline,whistle=map(int,subprocess.check_output(args,text=True).split())
    row=dict(case=label,play=play,roster=roster,side=side,open_ms=opened,deadline_ms=deadline,
             window='Ball Free' if play in PLAYS else 'observation',
             status='error',finish_ms=None,actor=None,margin_s=None,early_touches=[],detail='')
    last={};history={};touches=[];origin=None;pending=b'';packets=[];acted=None;finished=False
    own=side=='own';packet0=False;clock_end=0;physical=ROSTERS[roster][1]
    ball_play_requests=('walkToBallAndKick','dribble')
    def finish(status,detail,t,actor=None):
        row.update(status=status,detail=detail,finish_ms=t,actor=actor,margin_s=round((deadline-t)/1000,3) if t is not None else None)
    with tempfile.TemporaryDirectory(prefix='Restart_',dir=SCENES) as td, (d/'sim.log').open('wb') as log:
        xml,b=scene(Path(td),*item);(d/'scene.ros3').write_bytes(xml.read_bytes()); setup=f'{place} {whistle} {deadline+1000} {b[0]} {b[1]}'
        env=dict(os.environ,QT_QPA_PLATFORM='xcb',XDG_CONFIG_HOME=str(d/'qt'),BH_RESTART_SETUP=setup,BH_RESTART_TRACE=str(trace));start=time.monotonic();
        proc=subprocess.Popen([a.simrobot,'-noWindow',xml],cwd=ROOT,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,bufsize=0,start_new_session=True)
        try:
            with selectors.DefaultSelector() as sel:
                sel.register(proc.stdout,selectors.EVENT_READ)
                while not finished:
                    if b'\n' not in pending:
                        remaining=a.timeout-(time.monotonic()-start)
                        if remaining<=0 or not sel.select(remaining):raise TimeoutError(f'wall timeout after {a.timeout}s, sim={clock_end}ms')
                        block=os.read(proc.stdout.fileno(),65536)
                        if not block:raise RuntimeError('premature SimRobot exit '+str(proc.wait()))
                        log.write(block);pending+=block;continue
                    line,pending=pending.split(b'\n',1);q=line.decode(errors='replace').strip().split(',');tag=q[0]
                    if tag=='CLOCK':origin=int(q[1])
                    elif tag=='PACKET':packets.append(tuple(map(int,q[1:])));packet0=True
                    elif tag=='BEH' and origin is not None:
                        # Home and away shirt numbers are distinct in telemetry.
                        t=int(q[1])-origin;n=int(q[2]);last[n]=q[3:]; history.setdefault(n,[]).append((t,q[6],q[4],q[3],q[5],q[7]))
                    elif tag=='TOUCH':
                        t,n,foot=map(int,q[1:]);touches.append((t,n,foot))
                        if t<opened and n in physical and (not row['early_touches'] or n not in row['early_touches']):row['early_touches'].append(n)
                    elif tag=='BALL':
                        t=int(q[1]);clock_end=t
                        if t<opened:continue
                        x,y,z,vx,vy=map(float,q[2:]);dist=math.hypot(x-b[0],y-b[1]);velocity=math.hypot(vx,vy)
                        if not all(map(math.isfinite,(x,y,z,vx,vy))):raise ValueError('nonfinite ball physics')
                        if t<deadline and dist>=.15 and velocity>.1 and acted is None:
                            recent=next(((touch,n,foot) for touch,n,foot in reversed(touches) if opened<=touch<=t and t-touch<1200),None)
                            if recent:
                                touch,n,foot=recent
                                intent=any(touch-300<=bt<=t+60 and motion in ball_play_requests and state=='active' for bt,motion,_,_,_,state in history.get(n,[]))
                                if not own and n in physical:finish('fail','our contact before legal opponent restart',touch,n);break
                                if intent and foot:
                                    acted=(touch,n,t);row['ball_in_play_ms']=t;row['contact_ms']=touch
                        if acted and t<deadline:
                            _,n,kick_time=acted
                            if own and n not in physical:finish('fail','wrong team',t,n);break
                            if play=='goal' and own and 1 in physical and n!=1:finish('fail','outfielder took own goalkeeper restart',t,n);break
                            if play=='clear' and 1 in physical and mirror==1 and n!=1:finish('fail','in-area clearance executed by outfielder',t,n);break
                            if play=='clear' and roster=='duo' and mirror in (35,65) and n==1:finish('fail','restricted keeper chased ball beyond goal area',t,n);break
                            if own and play in ('goal','clear') and b[0]-x<1.:continue
                            if play in ('throw','corner') and (abs(x)>6.975 or abs(y)>4.475):finish('fail','kick did not enter field',t,n);break
                            finish('pass','legal contact and displacement'+('; cleared 1m' if own and play in ('goal','clear') else ''),t,n);break
                    elif tag=='REPLAY_DONE':
                        if not(packet0 and last and clock_end>=deadline):raise RuntimeError('no physics, cognition or deadline')
                        if play in PLAYS and not any(t>=deadline and state==3 and sp==0 and stopped==0 and team==255 and timer==0 for t,state,sp,stopped,team,timer,_,_ in packets):raise RuntimeError('missing Ball Free packet at expiry')
                        if play=='clear' and roster=='duo' and mirror in (35,65) and not any(opened<=t<deadline and n==1 for t,n,_ in touches):finish('pass-guard','keeper respected outside clearance limit (outfield conversion not verified)',deadline)
                        elif not own and not any(opened<=t<deadline and n in physical for t,n,_ in touches):finish('pass-defence','opponent window respected, no verified opponent restart',deadline)
                        else:finish('fail','no verified timely restart/clearance',deadline,acted[1] if acted else None)
                        finished=True
                    elif 'Assertion failed' in tag:raise RuntimeError(line.decode(errors='replace'))
        except (OSError,ValueError,RuntimeError,TimeoutError) as exc:finish('error',str(exc),None)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGTERM)
                try:proc.wait(timeout=6)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            proc.stdout.close()
        if row['early_touches'] and row['status']!='error':row['status']='fail';row['detail']+='; premature own contact'
        row['motions']={n:sorted({(s,m) for _,m,_,_,s,_ in r}) for n,r in history.items()};row['states']={n:sorted({g for _,_,_,g,_,_ in r}) for n,r in history.items()};row['last']=last
        row['touched_by']=sorted({n for t,n,_ in touches if opened<=t<deadline});row['packet_count']=len(packets)
        if play in PLAYS and row['status'].startswith('pass'):
            expected=side+{'goal':'GoalKick','corner':'CornerKick','kickoff':'KickOff','throw':'KickIn','direct':'DirectFreeKick'}[play]
            if not any(expected in row['states'].get(n,()) for n in physical):
                row.update(status='fail',detail=f'no active home robot ever entered {expected}')
        row['wall_s']=round(time.monotonic()-start,1);(d/'result.json').write_text(json.dumps(row,indent=2)+'\n')
    return row


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);p.add_argument('--params',required=True,type=Path)
    p.add_argument('--case-file',type=Path,help='explicit ordered list of fixture IDs (one per line), for disjoint workers')
    p.add_argument('--fail-fast',action='store_true',help='stop at the first incomplete physical restart (including defence-only results)')
    p.add_argument('--trace',type=Path,default=ROOT/'Build/Linux/validation/gc_trace');p.add_argument('--simrobot',type=Path,default=ROOT/'Build/Linux/RestartProbe/Develop/SimRobot');p.add_argument('--smoke',action='store_true');p.add_argument('--filter',default='');p.add_argument('--timeout',type=int,default=420);p.add_argument('--resume',action='store_true',help='reuse completed results from the same build; retain incomplete runs');a=p.parse_args();a.out=a.out.resolve();a.out.mkdir(parents=True,exist_ok=a.resume)
    scheduled={case_id(c):c for c in cases()}
    if a.case_file:
        ids=a.case_file.read_text().split(); unknown=set(ids)-scheduled.keys()
        if unknown or len(ids)!=len(set(ids)):p.error(f'unknown or duplicate fixture in {a.case_file}: {sorted(unknown)}')
    else:ids=scheduled
    selected=[scheduled[k] for k in ids if (not a.smoke or scheduled[k]==('goal','keeper','own',1)) and a.filter in k]
    if not selected:p.error('no matching fixtures')
    fingerprint={}
    for path in (a.simrobot.parent/'libSimulatedRobot.so',a.trace,a.params,Path(__file__),SCENES/'Includes/Fast.con',
                 ROOT/'Config/Scenarios/CompetitionWalk/K1/walkingEngine.cfg',ROOT/'Config/Behavior/FreeKicks/ownGoalKick.cfg',
                 ROOT/'Config/Behavior/KickOffs/ownKickOff.cfg'):
        with path.open('rb') as f:fingerprint[str(path)]=hashlib.file_digest(f,'sha256').hexdigest()
    version=a.out/'inputs.json'
    if version.exists() and json.loads(version.read_text())!=fingerprint:p.error('build/GC/runner changed; use a new output directory')
    version.write_text(json.dumps(fingerprint,indent=2)+'\n')
    with (a.out/'summary.csv').open('w',newline='') as f:
        fields='case status actor window open_ms contact_ms ball_in_play_ms finish_ms deadline_ms margin_s detail wall_s'.split();writer=csv.DictWriter(f,fields,extrasaction='ignore');writer.writeheader()
        for c in selected:
            previous=a.out/case_id(c)
            if a.resume and previous.is_dir():
                result=previous/'result.json'
                if result.is_file() and (row:=json.loads(result.read_text()))['status']!='error':
                    writer.writerow(row);f.flush();continue
                previous.rename(a.out/f'{case_id(c)}.incomplete.{time.time_ns()}')
            row=run(a,c,a.out);writer.writerow(row);f.flush();print(row['case'],row['status'],row['finish_ms'],row['actor'],row['detail'],flush=True)
            if row['status']=='error':return 2
            if a.fail_fast and row['status']!='pass':return 1
    return 0

if __name__=='__main__':raise SystemExit(main())
