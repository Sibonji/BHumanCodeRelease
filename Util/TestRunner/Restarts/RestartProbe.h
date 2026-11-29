#pragma once

// This file is compiled ONLY into the isolated restart-test plugin. Replay packets
// between the simulator and Cognition, leaving strategy, motion and physics intact.
#include "Representations/Communication/GameControllerData.h"
#include "Representations/Modeling/Whistle.h"
#include "Platform/Time.h"
#include <SimRobotCore3.h>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>

namespace RestartProbe
{
  using Packet = RoboCup::RoboCupGameControlData;
  static_assert(sizeof(Packet) == 158);
  inline std::vector<Packet> frames;
  inline unsigned origin, elapsed, placement, whistleAt, stop, lastFrame = ~0u, lastContact, lastBody;
  inline float bx, by;
  inline bool placed = false;
  inline bool lastFoot = false;
  inline SimRobotCore3::Body* ball = nullptr;

  inline void tick(SimRobot::Application& app)
  {
    if(!ball)
    {
      origin = Time::getCurrentSystemTime();
      const char* path = std::getenv("BH_RESTART_TRACE");
      auto* file = path ? std::fopen(path, "rb") : nullptr;
      if(!file) { std::fprintf(stderr,"Missing restart trace\n"); std::_Exit(2); }
      Packet p;
      while(std::fread(&p, sizeof(p), 1, file) == 1)
      {
        if(std::memcmp(p.header,"RGme",4) || p.version != GAMECONTROLLER_STRUCT_VERSION) std::_Exit(3);
        frames.push_back(p);
      }
      std::fclose(file);
      ball = static_cast<SimRobotCore3::Body*>(app.resolveObject("RoboCup.balls.ball", SimRobotCore3::body));
      const char* spec=std::getenv("BH_RESTART_SETUP");
      if(!ball || frames.empty() || !spec || std::sscanf(spec,"%u %u %u %f %f",&placement,&whistleAt,&stop,&bx,&by)!=5) std::_Exit(4);
      std::printf("CLOCK,%u\n",origin);
    }
    elapsed = Time::getCurrentSystemTime() - origin;
    if(!placed && elapsed >= placement)
    {
      const float xyz[] = {bx,by,.097f}; ball->move(xyz); ball->resetDynamics(); placed=true;
      std::printf("PLACE,%u,%.3f,%.3f\n",elapsed,bx,by);
    }
    const auto idx=std::min<size_t>(elapsed/500,frames.size()-1);
    if(lastFrame != idx)
    {
      lastFrame=static_cast<unsigned>(idx); const auto& f=frames[idx];
      std::printf("PACKET,%u,%u,%u,%u,%u,%d,%u,%u\n",elapsed,f.state,f.setPlay,f.stopped,f.kickingTeam,f.secondaryTime,f.teams[0].players[0].penalty,f.teams[0].players[1].penalty);
    }
    if(elapsed%20==0)
    {
      const float* p=ball->getPosition();const float* v=ball->getVelocity();
      std::printf("BALL,%u,%.5f,%.5f,%.5f,%.4f,%.4f\n",elapsed,p[0],p[1],p[2],v[0],v[1]);
      if(elapsed%200==0)std::fflush(stdout);
    }
    if(elapsed>=stop){std::puts("REPLAY_DONE");std::fflush(stdout);std::_Exit(0);}
  }

  inline void deliver(GameControllerData& data, Whistle& whistle)
  {
    if(frames.empty())return;
    static_cast<Packet&>(data)=frames[lastFrame];data.timeLastPacketReceived=origin+lastFrame*500;data.isTrueData=false;
    whistle=Whistle();
    if(whistleAt && elapsed>=whistleAt)
    {
      whistle.confidenceOfLastWhistleDetection=2.f;whistle.channelsUsedForWhistleDetection=2;
      whistle.lastTimeWhistleDetected=origin+whistleAt;
    }
  }

  inline void touch(unsigned robot, bool foot)
  {
    if(!placed)return;
    if(robot!=lastBody || elapsed-lastContact>12 || foot!=lastFoot)std::printf("TOUCH,%u,%u,%d\n",elapsed,robot,int(foot));
    // Keep dates of extended physical contact available, e.g. a foot pinning a ball.
    else if(elapsed%50==0)std::printf("TOUCH,%u,%u,%d\n",elapsed,robot,int(foot));
    lastBody=robot;lastContact=elapsed;lastFoot=foot;
  }
}
