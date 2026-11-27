#include "SkillBehaviorControl.h"

option((SkillBehaviorControl) HandlePlayingOptions,
       load((std::vector<cabsl::Cabsl<SkillBehaviorControl>::OptionInfos::Option>) options))
{
  common_transition
  {
    if(k1BallKickDemo)
      goto searchAndKick;
    goto initial;
  }

  // The default state is "playing".
  initial_state(initial)
  {
    action
    {
      if(!select_option(options))
      {
        executeRequest();
        handleWalkSpeedAtFieldBorder();
      }
    }
  }

  state(searchAndKick)
  {
    action
    {
      // Zero means no detection yet, even if simulation time is still inside a freshness window.
      if(theBallModel.timeWhenLastSeen == 0)
        DemoSearchForBall();
      else
        DemoSoccer(); // searches on loss, tracks with LookAtBall, requests the normal dynamic kick
    }
  }
}
