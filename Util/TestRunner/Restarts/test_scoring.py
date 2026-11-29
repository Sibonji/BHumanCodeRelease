"""Validate the physical pass/fail criteria independently of match performance."""
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import run


class RestartScoring(unittest.TestCase):
    def evaluate(self, observations, roster='keeper', play='goal', side='own'):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp); trace=d/'referee';sim=d/'sim'
            trace.write_text('#!/bin/sh\ntouch "$5"\necho 3000 8000 53000 0\n');trace.chmod(0o700)
            common=['CLOCK,100000','PACKET,0,3,5,1,5,45,0,0','PACKET,8000,3,5,0,5,45,0,0',
                    'BEH,108000,1,ownGoalKick,playBall,clear,walkToBallAndKick,active,10,0,-1,0,0,10,1,0',
                    'BEH,108000,2,ownGoalKick,playBall,clear,walkToBallAndKick,active,10,0,-1,0,0,10,1,0']
            if play=='corner':
                common=[l.replace('ownGoalKick',side+'CornerKick') for l in common]
                if side=='opponent':common.append(common[-1].replace('108000,2,','108000,22,'))
            end=['PACKET,53000,3,0,0,255,0,0,0','BALL,54000,5.0,1.975,.095,0,0','REPLAY_DONE']
            sim.write_text("#!/bin/sh\ncat <<'EVENTS'\n"+'\n'.join(common+observations+end)+'\nEVENTS\n');sim.chmod(0o700)
            a=SimpleNamespace(trace=trace,params=d/'params',simrobot=sim,timeout=3)
            return run.run(a,(play,roster,side,1),d)

    def test_foot_and_motion_and_1m_progress_required(self):
        samples=['BALL,8100,5.8,1.975,.095,-2,0','BALL,8500,4.99,1.975,.095,-2,0']
        self.assertEqual(self.evaluate(['TOUCH,8050,1,0']+samples)['status'],'fail')
        self.assertEqual(self.evaluate(['TOUCH,8050,1,1',samples[0]])['status'],'fail')
        row=self.evaluate(['TOUCH,8050,1,1']+samples)
        self.assertEqual((row['status'],row['actor'],row['finish_ms'],row['margin_s']),('pass',1,8500,44.5))

    def test_wrong_taker_early_or_late_never_pass(self):
        samples=['BALL,8100,4.9,1.975,.095,-2,0']
        self.assertEqual(self.evaluate(['TOUCH,8050,2,1']+samples,'duo')['status'],'fail')
        self.assertEqual(self.evaluate(['TOUCH,7950,1,1','TOUCH,8050,1,1']+samples)['status'],'fail')
        self.assertEqual(self.evaluate(['TOUCH,53000,1,1','BALL,53100,4.9,1.975,.095,-2,0'])['status'],'fail')

    def test_corner_cross_enters_pitch_for_either_team(self):
        for side,n,k in [('own',2,-1),('opponent',22,1)]:
            for y,expected in [(4.25,'pass'),(4.7,'fail')]:
                events=[f'TOUCH,8050,{n},1',f'BALL,8100,{k*6.70},{y},.095,1,-1']
                with self.subTest(side=side,y=y):
                    self.assertEqual(self.evaluate(events,'duo','corner',side)['status'],expected)
