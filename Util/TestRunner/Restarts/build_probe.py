"""Link a measurement-only SimRobot plugin from the local Develop build (Linux/Ninja)."""
import argparse
import json
from pathlib import Path
import shlex
import shutil
import subprocess

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
BUILD=ROOT/'Build/Linux/CMake/Develop'
DEST=ROOT/'Build/Linux/RestartProbe/Develop'


def main():
    global DEST
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dest',type=Path,default=DEST,help='separate output path for an A/B comparison')
    parser.add_argument('--prepare-only',action='store_true',help='compile the probes; link only after SimRobot itself is ready')
    parser.add_argument('--decisions',action='store_true',help='log strategy assignments, CABSL states and waiting-pose errors (diagnostic plugin only)')
    parser.add_argument('--match',action='store_true',help='observe a live two-half game with the built-in referee instead of replaying packets')
    opt=parser.parse_args(); DEST=opt.dest.resolve(); DEST.mkdir(parents=True,exist_ok=True); db=json.loads((BUILD/'compile_commands.json').read_text())
    headers='#include "RestartProbe.h"\n'
    changes={
      'RoboCupCtrl.cpp': [('void RoboCupCtrl::update()\n{','void RoboCupCtrl::update()\n{\n  RestartProbe::tick(*application);'),
                          ('  if(body == drillKeeper &&','  RestartProbe::touch(SimulatedRobot::getNumber(body), geom2.getParentBody()->getFullName().endsWith("Foot"));\n  if(body == drillKeeper &&')],
      'LocalConsole.cpp':[('ctrl->gameController.getWhistle(whistle);','ctrl->gameController.getWhistle(whistle);\n      RestartProbe::deliver(gameControllerData, whistle);')],
      'SkillBehaviorControl.cpp': [('  theLibCheck.performCheck();','''  const auto now = theFrameInfo.time;
  static thread_local unsigned prev = 0;
  if(now - prev >= 60)
  {
    prev = now;
    std::printf("BEH,%u,%d,%s,%s,%s,%s,%s,%d,%u,%d,%.1f,%.1f,%.0f,%d,%d\\n", now, theGameState.playerNumber + (Global::getSettings().teamNumber == 70 ? 20 : 0),
                TypeRegistry::getEnumName(theGameState.state), TypeRegistry::getEnumName(theStrategyStatus.role),
                TypeRegistry::getEnumName(theSkillRequest.skill), TypeRegistry::getEnumName(theMotionRequest.motion),
                TypeRegistry::getEnumName(theGameState.playerState), theFrameInfo.getTimeSince(theBallModel.timeWhenLastSeen),
                theMotionInfo.lastKickTimestamp, theSkillRequest.passTarget, theRobotPose.translation.x(), theRobotPose.translation.y(),
                theFieldBall.positionRelative.norm(), int(theClearTarget.isValid), int(theGameState.stopped));
  }
  theLibCheck.performCheck();''')]
    }
    if opt.decisions:
        source,body=changes['SkillBehaviorControl.cpp'][0]
        body=body.replace('    prev = now;', '''    prev = now;
    const int n = theGameState.playerNumber + (Global::getSettings().teamNumber == 70 ? 20 : 0);
    std::printf("POSE,%u,%d,%s,%s,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f,%.2f,%.1f,%.1f,%d,%zu,%d\\n", now,n,
                TypeRegistry::getEnumName(theStrategyStatus.position),TypeRegistry::getEnumName(theStrategyStatus.acceptedSetPlay),
                theRobotPose.rotation.toDegrees(),theRobotPose.translation.x(),theRobotPose.translation.y(),
                theSkillRequest.target.translation.x(),theSkillRequest.target.translation.y(),theSkillRequest.target.rotation.toDegrees(),
                theMotionRequest.walkTarget.translation.x(),theMotionRequest.walkTarget.translation.y(),theMotionRequest.walkTarget.rotation.toDegrees(),
                theFieldBall.positionOnField.x(),theFieldBall.positionOnField.y(),int(theMotionRequest.keepTargetRotation),
                theMotionRequest.obstacleAvoidance.path.size(),int(theGameState.kickOffSetupFromTouchlines));
    for(const auto& node : theActivationGraph.graph)
      std::printf("NODE,%u,%d,%s,%s,%d\\n",now,n,node.option.c_str(),node.state.c_str(),node.stateTime);''')
        changes['SkillBehaviorControl.cpp']=[(source,body)]
        anchor='const Pose2f targetPose = calculateWaitingPose();\n      if(targetPose.translation.squaredNorm()'
        changes['GoToBallWaitAndKick.cpp']=[(anchor,'''const Pose2f targetPose = calculateWaitingPose();
      static thread_local unsigned lastTrace = 0;
      if(theFrameInfo.time - lastTrace >= 50)
      {
        lastTrace = theFrameInfo.time;
        std::printf("WAIT,%u,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d\\n", theFrameInfo.time,theGameState.playerNumber,
                    targetPose.translation.x(),targetPose.translation.y(),targetPose.rotation.toDegrees(),kickDistanceThreshold,
                    kickAngleThreshold.toDegrees(),theSkillRequest.passTarget,static_cast<int>(action_done));
      }
      if(targetPose.translation.squaredNorm()''')]
        anchor='  theBehavior.postProcess();'
        changes['StrategyBehaviorControl.cpp']=[(anchor,'''  if(self && theGameState.isReady())
  {
    static thread_local unsigned lastTrace = 0;
    if(theFrameInfo.time - lastTrace >= 80)
    {
      lastTrace = theFrameInfo.time;
      for(const auto& a : agents)
        std::printf("AGENT,%u,%d,%d,%s,%s,%u,%.1f,%.1f,%.1f,%.1f\\n",theFrameInfo.time,self->number,a.number,
                    TypeRegistry::getEnumName(a.position),TypeRegistry::getEnumName(a.role),a.timestamp,
                    a.lastKnownPose.translation.x(),a.lastKnownPose.translation.y(),a.baseTranslation.x(),a.baseTranslation.y());
    }
  }
''' + anchor)]
    if opt.match:
        del changes['LocalConsole.cpp']
        changes['RoboCupCtrl.cpp']=[('  if(body == drillKeeper &&', '''  static unsigned touchTime = 0, touchPlayer = 0;
  static bool lastFoot = false;
  const unsigned now = Time::getCurrentSystemTime(), player = SimulatedRobot::getNumber(body);
  const bool foot = geom2.getParentBody()->getFullName().endsWith("Foot");
  if(player != touchPlayer || foot != lastFoot || now - touchTime >= 80)
  {
    std::printf("CONTACT,%u,%u,%d\\n",now,player,int(foot));
    touchTime=now; touchPlayer=player; lastFoot=foot;
  }
  if(body == drillKeeper &&''')]
        changes['GameController.cpp']=[('          r.info->penalty = PENALTY_ILLEGAL_POSITIONING;', '''          std::printf("RULE,%u,%d,setup_position,%.0f,%.0f\\n",Time::getCurrentSystemTime(),i+1,r.lastPose.translation.x(),r.lastPose.translation.y());
          r.info->penalty = PENALTY_ILLEGAL_POSITIONING;'''),('        VERIFY(penalty(i, leavingTheField));','''      {
        std::printf("RULE,%u,%d,left_carpet,%.0f,%.0f\\n",Time::getCurrentSystemTime(),i+1,r.lastPose.translation.x(),r.lastPose.translation.y());
        VERIFY(penalty(i, leavingTheField));
      }'''),('        VERIFY(penalty(i, illegalPosition));','''      {
        const char* reason = inOpponentHalfBeforeBallIsInPlay() ? "kickoff_encroachment" : inPenaltyAreaDuringPenaltyKick() ? "penalty_area" : inFullOwnGoalArea() ? "goal_area_full" : "restart_distance";
        std::printf("RULE,%u,%d,%s,%.0f,%.0f\\n",Time::getCurrentSystemTime(),i+1,reason,r.lastPose.translation.x(),r.lastPose.translation.y());
        VERIFY(penalty(i, illegalPosition));
      }'''),('  gameControllerData.isTrueData = automatic & bit(trueGameState);','''  gameControllerData.isTrueData = automatic & bit(trueGameState);
  const unsigned now=Time::getCurrentSystemTime();
  static unsigned next=0, previous=~0u;
  const unsigned key=gameControllerData.state | (gameControllerData.setPlay<<4) | (gameControllerData.kickingTeam<<8) | (gameControllerData.firstHalf<<16);
  if(now>=next || key!=previous || gameControllerData.state==STATE_FINISHED)
  {
    next=now+200; previous=key;
    Vector2f ball; SimulatedRobot::getAbsoluteBallPosition(ball);
    std::printf("REF,%u,%d,%d,%d,%d,%d,%d,%d,%.1f,%.1f\\n",now,gameControllerData.firstHalf,gameControllerData.state,gameControllerData.setPlay,
                gameControllerData.kickingTeam,gameControllerData.secsRemaining,gameControllerData.teams[0].score,gameControllerData.teams[1].score,ball.x(),ball.y());
    for(int i=0;i<numOfRobots;++i) if(robots[i].simulatedRobot)
    {
      auto& r=robots[i]; std::printf("BODY,%u,%d,%d,%d,%.1f,%.1f,%.3f\\n",now,i+1,r.info->penalty,r.info->secsTillUnpenalised,r.lastPose.translation.x(),r.lastPose.translation.y(),static_cast<float>(r.lastPose.rotation));
    }
    std::fflush(stdout);
  }
  if(gameControllerData.state==STATE_FINISHED && gameControllerData.secsRemaining<=0)
  {
    if(gameControllerData.firstHalf) { VERIFY(initial()); VERIFY(setHalf(2)); VERIFY(kickOff(1)); VERIFY(ready()); }
    else { std::puts("MATCH_FINISHED"); std::fflush(stdout); std::_Exit(0); }
  }''')]
    sub={}
    for name,edits in changes.items():
        entry=next(it for it in db if Path(it['file']).name==name and '.dir/' in it['command'] and 'Booster' not in it['command'].split(' -o ')[1].split()[0]); orig=Path(entry['file']); text=orig.read_text()
        for old,new in edits:
            if text.count(old)!=1:raise RuntimeError(f'{name}: ambiguous/missing probe anchor {old}')
            text=text.replace(old,new)
        copied=DEST/name; text=(headers if not opt.match and name in ('RoboCupCtrl.cpp','LocalConsole.cpp') else '#include <cstdio>\n#include <cstdlib>\n')+text
        if not copied.exists() or copied.read_text()!=text:copied.write_text(text)
        args=shlex.split(entry['command']);oi=args.index('-o')+1;object_name=args[oi];obj=DEST/(name+'.o');sub[object_name]=str(obj)
        # Build with the checkout's actual flags and precompiled headers.
        args[oi]=str(obj);args[args.index('-c')+1]=str(copied);args.extend(('-iquote',str(orig.parent),'-iquote',str(HERE)))
        stamp=DEST/(name+'.args');signature=shlex.join(args);deps=[copied,HERE/'RestartProbe.h',BUILD/object_name]
        if (not obj.exists() or not stamp.exists() or stamp.read_text()!=signature or
            any(not f.exists() or f.stat().st_mtime_ns>obj.stat().st_mtime_ns for f in deps)):
            subprocess.run(args,cwd=BUILD,check=True);stamp.write_text(signature)
    if opt.prepare_only:return
    products=ROOT/'Build/Linux/SimRobot/Develop'
    for f in products.iterdir():
        if f.name=='libSimulatedRobot.so' or not f.is_file():continue
        if f.name=='SimRobot':shutil.copy2(f,DEST/f.name)
        elif not (DEST/f.name).exists():(DEST/f.name).symlink_to(f)
    lines=subprocess.check_output(['ninja','-t','commands','SimulatedRobot'],cwd=BUILD,text=True).splitlines()
    link=next(shlex.split(line)[2:-2] for line in lines if '-shared ' in line and 'libSimulatedRobot.so ' in line)
    if not sub.keys() <= set(link):raise RuntimeError('probe objects do not match link manifest')
    link=[sub.get(s,s) for s in link];link[link.index('-o')+1]=str(DEST/'libSimulatedRobot.so');subprocess.run(link,cwd=BUILD,check=True)
    print(DEST/'SimRobot')

if __name__=='__main__':main()
