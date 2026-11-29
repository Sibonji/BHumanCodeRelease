"""Run/inspect one live K1 3v3, two normal 10-minute halves. No prerecorded referee packets."""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import csv
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import run

PLAY = {0:'open', 1:'direct', 2:'indirect', 3:'penalty', 4:'throw', 5:'goal', 6:'corner'}
SHIRTS = {1,2,3,21,22,23}


def verify_restarts(directories):
    planned = {run.case_id(c) for c in run.cases()}
    seen = {}
    revision = None
    for d in directories:
        signature = {Path(k).name:v for k,v in json.loads((d/'inputs.json').read_text()).items()}
        if revision is not None and signature != revision:
            raise ValueError('different builds or test inputs')
        revision = signature
        for key in planned:
            f = d/key/'result.json'
            if not f.is_file():continue
            r = json.loads(f.read_text()); assert r['case']==key
            if key in seen or r['status'] != 'pass':raise ValueError(f'{key}: duplicate or {r["status"]}')
            seen[key] = r
    if planned != seen.keys():raise ValueError(f'missing {len(planned-seen.keys())} physical verdicts')
    return revision


def play(args):
    proof = verify_restarts(args.gate)
    args.out.mkdir(parents=True,exist_ok=False)
    (args.out/'restart-inputs.json').write_text(json.dumps(proof,indent=2)+'\n')
    with tempfile.TemporaryDirectory(prefix='Match3v3_',dir=run.SCENES) as td:
        td=Path(td); scene=td/'GameFast3v3M.ros3'; shutil.copyfile(run.SCENES/'K1'/scene.name,scene)
        commands=(run.SCENES/'K1/GameFast3v3M.con').read_text()+'\nrobot all\nst on\ndt off\ngc competitionTypeMiddle 3\ngc kickOff firstTeam\ngc ready\n'
        scene.with_suffix('.con').write_text(commands); shutil.copyfile(scene,args.out/scene.name);(args.out/'commands.con').write_text(commands)
        env=dict(os.environ,QT_QPA_PLATFORM='xcb',XDG_CONFIG_HOME=str(args.out/'qt'),
                 BH_SPEED_LOG_PATH=str(args.out/'ground-truth.csv'),BH_SPEED_SAMPLE_MS='200')
        with (args.out/'match.log').open('wb') as out:subprocess.run([args.simrobot.resolve(),'-noWindow',scene],cwd=run.ROOT,env=env,stdout=out,stderr=subprocess.STDOUT,timeout=args.timeout,check=True)
    analyze(args.out)


def table(path, cols, rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,cols);w.writeheader();w.writerows(rows)


def analyze(d):
    refs=[]; contacts=[];rules=defaultdict(list);bodies=defaultdict(list);bh=defaultdict(list);finished=False
    with (d/'match.log').open(errors='replace') as f:
        for line in f:
            a=line.strip().split(','); tag=a[0]
            if tag=='REF':refs.append((int(a[1]),*map(int,a[2:9]),*map(float,a[9:11])))
            elif tag=='CONTACT':contacts.append(tuple(map(int,a[1:])))
            elif tag=='RULE':rules[int(a[2])].append((int(a[1]),a[3],float(a[4]),float(a[5])))
            elif tag=='BODY':bodies[int(a[2])].append((int(a[1]),int(a[3]),int(a[4]),*map(float,a[5:8])))
            elif tag=='BEH':bh[int(a[2])].append((int(a[1]),*a[3:9]))
            elif tag=='MATCH_FINISHED':finished=True
    if not finished or set(bodies)!=SHIRTS or set(bh)!=SHIRTS or {r[1] for r in refs}!={0,1}:raise ValueError('missing final whistle, half, robot or telemetry')
    refs.sort();clock=[r[0] for r in refs];t0=clock[0];contacts.sort();ends=clock[-1];halves={r[1] for r in refs if r[2]==4 and r[5]<=0};assert halves=={0,1}
    def ref(t):return refs[max(0,bisect_right(clock,t)-1)]
    def seconds(t):return round((t-t0)/1000,3)
    penalties=[];stops=[];restarts=[];perceived_penalties=[]
    for n,rows in bodies.items():
        rows.sort();enabled=0;last_code=0
        for t,code,ttl,x,y,yaw in rows+[(ends,0,0,0.,0.,0.)]:
            if code!=last_code:
                if last_code:
                    penalties.append(dict(player=n,code=last_code,rule=reason,start_s=seconds(enabled),duration_s=round((t-enabled)/1000,2),initial_countdown=first_ttl,x_mm=px,y_mm=py))
                if code:
                    enabled=t;first_ttl=ttl;px=x;py=y
                    event=next((e for e in reversed(rules[n]) if abs(t-e[0])<=250),None)
                    reason=event[1] if event else 'gc_code_'+str(code)
                    if event:px,py=event[2:]  # pose at the offence, before bench placement
                last_code=code
        beh=sorted(bh[n]); times=[v[0] for v in beh];start=None
        # Cognition and the referee can disagree; record both clocks so repeated
        # 30 s offences are distinguishable from a robot failing to rejoin on release.
        state=None;body_times=[v[0] for v in rows]
        for t,*_,ps,age in beh+[(ends,'','','','','end','')]:
            if state!=ps or (state and t-previous_t>1500):
                if state and state.startswith('penalized'):
                    until=min(t,previous_t+1500);overlap=0
                    i=max(0,bisect_right(body_times,since)-1)
                    while i<len(rows) and rows[i][0]<until:
                        at,official,*_=rows[i];end=min(until,body_times[i+1] if i+1<len(rows) else ends)
                        if official:overlap+=max(0,end-max(at,since))
                        i+=1
                    perceived_penalties.append(dict(player=n,player_state=state,start_s=seconds(since),duration_s=round((until-since)/1000,2),without_official_penalty_s=round((until-since-overlap)/1000,2)))
                state=ps;since=t
            previous_t=t
        # Body remains within 18 cm AND 15 degrees of a fixed pose for at least five seconds in live play.
        def close(t):
            nonlocal start
            if start is not None and t-start>=5000:
                typical,mcount=labels.most_common(1)[0];role,skill,motion,playerstate=typical
                if playerstate!='active':label='player_not_active'
                elif motion.startswith('walk') and mcount>sum(labels.values())*.5:label='motion_requested_but_stationary'
                elif role=='goalkeeper':label='goal_coverage'
                elif skill=='stand' or motion=='stand':label='tactical_or_skill_wait'
                else:label='inspect'
                stops.append(dict(player=n,start_s=seconds(start),duration_s=round((t-start)/1000,2),category=label,role=role,skill=skill,motion=motion,x_mm=px,y_mm=py))
            start=None
        for t,code,ttl,x,y,yaw in rows:
            ri=ref(t);bi=bisect_right(times,t)-1
            if code or ri[2]!=3 or bi<0 or t-times[bi]>1500:close(t);continue
            if start is not None and (math.hypot(px-x,py-y)>180 or abs(math.remainder(yaw-pyaw,2*math.pi))>.262):close(t)
            if start is None:start=t;px=x;py=y;pyaw=yaw;labels=Counter()
            _,gs,role,skill,motion,ps,_=beh[bi];labels[(role,skill,motion,ps)]+=1
        close(ends)
    prev=None
    for i,r in enumerate(refs):
        t,half,state,sp,team,remaining,hscore,ascore,x,y=r
        if state==3 and ((sp and (prev is None or prev[2:5]!=(state,sp,team))) or (not sp and prev and prev[2]==2)):
            name=PLAY.get(sp,str(sp)) if sp else 'kickoff';end=min(t+(30000 if sp else 10000),ends); next_state='time window'
            for s in refs[i+1:]:
                if s[0]>end+200:break
                if s[2]!=3 or s[1]!=half or (s[3],s[4])!=(sp,team):end=s[0];next_state='referee transition';break
            # First physical contact and first issuing team's foot contact; never infer a kick from a timer expiry.
            touch=[c for c in contacts if t<=c[0]<=end];eligible=[c for c in touch if c[2] and (c[1]<=20)==(team==5)]
            kick=None
            for c in eligible:
                # Ignore referee teleports after goals or a new set play. Corroborate touches against ball displacement in open field.
                rb=ref(c[0]);j=bisect_right(clock,c[0]);
                if any(math.hypot(nr[8]-rb[8],nr[9]-rb[9])>=150 and nr[2]==3 and nr[3] in (sp,0) for nr in refs[j:j+5]):kick=c;break
            restarts.append(dict(half=1 if half else 2,type=name,team=team,start_s=seconds(t),duration_s=round((end-t)/1000,2),first_touch=touch[0][1] if touch else '',foot_and_ball_player=kick[1] if kick else '',kick_after_s=round(max(0,kick[0]-t)/1000,2) if kick else '',end_observed=next_state))
        prev=r
    table(d/'penalties.csv','player code rule start_s duration_s initial_countdown x_mm y_mm'.split(),penalties)
    table(d/'player-state.csv','player player_state start_s duration_s without_official_penalty_s'.split(),perceived_penalties)
    table(d/'stops.csv','player start_s duration_s category role skill motion x_mm y_mm'.split(),sorted(stops,key=lambda r:-r['duration_s']))
    table(d/'restarts.csv','half type team start_s duration_s first_touch foot_and_ball_player kick_after_s end_observed'.split(),restarts)
    # A successful first touch does not prove the players returned to open play.
    # Compare each explicit set-play -> NONE edge with the independent Cognition
    # stream. Do not treat the hidden kick-off after SET as a stale free kick.
    stale=[]
    kinds={1:'DirectFreeKick',2:'IndirectFreeKick',4:'KickIn',5:'GoalKick',6:'CornerKick'}
    for i in range(1,len(refs)):
        a,b=refs[i-1],refs[i]
        if not (a[1:3]==b[1:3] and a[2]==3 and a[3] in kinds and b[3]==0):continue
        until=next((nr[0] for nr in refs[i+1:] if nr[1:4] != b[1:4]),ends)
        for n in SHIRTS:
            label=('own' if (n<=20)==(a[4]==5) else 'opponent')+kinds[a[3]]
            since=last=None
            def record():
                if since is not None and last-since>1500:
                    stale.append(dict(half=1 if b[1] else 2,player=n,old_state=label,gc_cleared_s=seconds(b[0]),first_s=seconds(since),last_s=seconds(last),duration_s=round((last-since)/1000,2),gc_kicking_team=b[4]))
            for t,gs,*rest in bh[n]:
                if t<b[0]:continue
                if t>=until:break
                if gs!=label or rest[3]!='active' or (last and t-last>1500):record();since=last=None
                if gs==label and rest[3]=='active':
                    if since is None:since=t
                    last=t
            record()
    table(d/'stale-restarts.csv','half player old_state gc_cleared_s first_s last_s duration_s gc_kicking_team'.split(),sorted(stale,key=lambda r:-r['duration_s']))
    repeated=Counter((p['player'],p['rule']) for p in penalties);unusual=[p for p in penalties if p['duration_s']>31 or repeated[p['player'],p['rule']]>1]
    result=dict(score=refs[-1][6:8],duration_s=seconds(ends),restart_counts=dict(Counter(r['type'] for r in restarts)),penalty_counts=dict(Counter(r['rule'] for r in penalties)),repeat_or_long=unusual,unexplained_penalized=[r for r in perceived_penalties if r['without_official_penalty_s']>1.5],stationary_counts=dict(Counter(r['category'] for r in stops)),longest_motion_stalls=sorted((s for s in stops if s['category']=='motion_requested_but_stationary'),key=lambda r:-r['duration_s'])[:10]);(d/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--out',type=Path,required=True);parser.add_argument('--analyze',action='store_true');parser.add_argument('--gate',type=Path,nargs='+');parser.add_argument('--simrobot',type=Path);parser.add_argument('--timeout',type=int,default=18000);args=parser.parse_args();args.out=args.out.resolve()
    if args.analyze:analyze(args.out)
    elif args.gate and args.simrobot:play(args)
    else:parser.error('--gate and --simrobot required for a live match')
