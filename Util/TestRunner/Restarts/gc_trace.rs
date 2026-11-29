//! Emit official player packets on a simulation clock (no UDP, no wall-clock sleeps).
//! Arguments: competition params.yaml, restart, side, own roster (5 penalty codes), output.
use std::{env, fs, io::Write, time::Duration};
use game_controller_core::{GameController, action::VAction, actions::*, log::NullLogger, types::*};
use game_controller_msgs::ControlMessage;

fn apply(gc: &mut GameController, a: VAction) { let name=format!("{a:?}"); assert!(gc.apply(a, ActionSource::User),"illegal referee action: {name}"); }
fn main() {
    let a: Vec<String> = env::args().collect();
    let comp: CompetitionParams = serde_yaml::from_slice(&fs::read(&a[1]).unwrap()).unwrap();
    let kind = a[2].as_str(); let side = if a[3] == "own" {Side::Home} else {Side::Away};
    let game: GameParams = serde_yaml::from_str("teams: {home: {number: 5, fieldPlayerColor: red, goalkeeperColor: blue}, away: {number: 70, fieldPlayerColor: white, goalkeeperColor: purple}}\nkickOffSide: home\nsideMapping: homeDefendsLeftGoal").unwrap();
    let mut gc = GameController::new(Params {competition:comp, game}, Box::new(NullLogger));
    let sp = match kind { "kickoff"=>SetPlay::KickOff, "goal"=>SetPlay::GoalKick, "corner"=>SetPlay::CornerKick,
        "throw"=>SetPlay::ThrowIn,"direct"=>SetPlay::DirectFreeKick,
        "clear"=>SetPlay::NoSetPlay,_=>panic!("unsupported restart: {kind}") };
    let kickoff = sp==SetPlay::KickOff;
    let open: u32 = if kickoff {25000} else {8000};
    let placement: u32 = 3000;
    // Start from a match snapshot. Only initial setup is synthetic; actions, delayed
    // player states, expiration and packet serialization come from the match GC.
    { let ctx = gc.get_context(false); let g=ctx.game;
      if !kickoff { g.state=State::Playing; }
      g.kicking_side=if kickoff {Some(side)}else{None};
      for (i,b) in a[4].bytes().enumerate() {g.teams[Side::Home].players[i].penalty=match b {b'A'=>Penalty::NoPenalty,b'R'=>Penalty::SentOff,b'X'=>Penalty::Substitute,_=>panic!("bad roster")};}
      for (i,player) in g.teams[Side::Away].players.iter_mut().enumerate() {
          let designated=if kind=="goal" {0}else{1};
          player.penalty=if side==Side::Away && i==designated {Penalty::NoPenalty}else{Penalty::Substitute};
      }
      g.stopped=!kickoff;
    }
    let mut f=fs::File::create(&a[5]).unwrap(); let mut release=None; let mut previous_owned=false;
    let max_t = open + if kind=="clear" {18000} else {65000};
    for t in (0..=max_t).step_by(500) {
        if t==placement && kind!="clear" {
            apply(&mut gc,VAction::StartSetPlay(StartSetPlay{side:Some(side),set_play:sp}));
        }
        if kickoff && t==open-2500 {apply(&mut gc,VAction::WaitForSetPlay(WaitForSetPlay));}
        if t==open {
            if kickoff {apply(&mut gc,VAction::FreeSetPlay(FreeSetPlay));}
            else {apply(&mut gc,VAction::StopPlay(StopPlay{resume:true}));}
        }
        let packet: bytes::Bytes = ControlMessage::new(gc.get_game(true),&gc.params,(t/500) as u8,false).into();
        assert!(packet.len()==158 && &packet[..4]==b"RGme" && packet[4]==20);
        let g=gc.get_game(false);
        let owned=g.set_play!=SetPlay::NoSetPlay && g.kicking_side.is_some();
        if t>=open && previous_owned && !owned {release=Some(t);}
        previous_owned=owned;
        f.write_all(&packet).unwrap();
        if release.is_some_and(|r| t>=r+1500) {break;}
        gc.seek(Duration::from_millis(500));
    }
    if kind!="clear" {assert!(release.is_some());}
    let deadline=release.unwrap_or(max_t-500);
    println!("{placement} {open} {deadline} {}", if kickoff {open} else {0});
}
