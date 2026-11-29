import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest

import match_audit


class MatchAudit(unittest.TestCase):
    def test_stale_goal_kick_ends_at_actual_cognition_transition(self):
        lines=[]
        for t in range(1000, 6001, 200):
            half=int(t<5800);state=4 if t in (5600,6000) else 3
            sp=5 if t<2000 else 0
            lines.append(f'REF,{t},{half},{state},{sp},5,0,0,0,100,100')
            for n in match_audit.SHIRTS:
                gs='ownGoalKick' if n==1 and t<4600 else 'playing'
                lines.append(f'BODY,{t},{n},0,0,0,0,0')
                lines.append(f'BEH,{t},{n},{gs},defender,stand,stand,active,0')
        with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
            d=Path(td);(d/'match.log').write_text('\n'.join(lines+['MATCH_FINISHED'])+'\n');match_audit.analyze(d)
            with (d/'stale-restarts.csv').open() as f:rows=list(match_audit.csv.DictReader(f))
            self.assertEqual([(r['player'],r['old_state'],float(r['duration_s']),r['gc_kicking_team']) for r in rows],[('1','ownGoalKick',2.4,'5')])

    def test_prewhistle_touch_is_not_a_kick_and_official_penalty_is_not_a_motion_stall(self):
        # Six stationary robots. #1 is officially excluded twice by the same rule;
        # only his active teammate #2 requests walking for a prolonged period.
        lines = ['RULE,1200,1,restart_distance,500,0', 'RULE,33000,1,restart_distance,500,0',
                 'CONTACT,1198,2,1', 'CONTACT,1980,2,1']
        for t in range(1000, 67401, 200):
            half = 1 if t < 67000 else 0
            state = 2 if t == 1000 else 4 if t in (66800, 67400) else 3
            lines.append(f'REF,{t},{half},{state},0,5,{0 if state==4 else 1},0,0,{0 if t<2100 else 250},0')
            for n in match_audit.SHIRTS:
                code = int(n == 1 and (1200<=t<31200 or 33000<=t<63000))
                lines.append(f'BODY,{t},{n},{code},{30 if code else 0},500,0,0')
                motion = 'walkToPose' if n in (1,2) else 'stand'
                penalized=code or (n==1 and 31200<=t<33000)  # delayed release seen only in Cognition
                lines.append(f'BEH,{t},{n},playing,defender,walk,{motion},{"penalizedIllegalPosition" if penalized else "active"},0')
        lines.append('MATCH_FINISHED')
        with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
            d=Path(td); (d/'match.log').write_text('\n'.join(lines)+'\n'); match_audit.analyze(d)
            r=json.loads((d/'result.json').read_text());self.assertEqual(r['penalty_counts'],{'restart_distance':2});self.assertEqual(len(r['repeat_or_long']),2)
            self.assertEqual([p['duration_s'] for p in r['repeat_or_long']],[30.,30.]);self.assertEqual(r['longest_motion_stalls'][0]['player'],2)
            self.assertEqual(r['unexplained_penalized'][0]['without_official_penalty_s'],1.8)
            with (d/'restarts.csv').open() as f:
                restart=next(match_audit.csv.DictReader(f));self.assertAlmostEqual(float(restart['kick_after_s']),.78)
