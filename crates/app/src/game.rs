//! The game: the ported simulation (sim::game::World), stepped at the physics rate while a match is
//! being played, and driven by the keyboard or a controller the way the browser game drives it
//! (js/main.js driverCommand, js/input.js). Behind the menus it's the field with its FUEL.
//!
//! Keyboard: WASD drive, Q/E (or the arrows, or J/L) turn, Shift intake, Space shoot, R pass, F
//! eject, G CHUTE DOOR, H throw (your HUMAN PLAYER), C climber up / down, X slow, Esc pause, Backspace restart. Controller: left stick drive, right stick turn, left
//! trigger intake, right trigger shoot, right bumper pass, left bumper eject, X CHUTE DOOR, Y throw, A climber,
//! left stick click slow,
//! Menu pause, View restart. Stick up drives away from the camera (from the
//! driver station, downfield); [ ] or the D-pad change the camera (camera.rs).

use bevy::prelude::*;
use sim::constants::{Alliance, PHYSICS_DT, TIMING};
use sim::game::{Settings as SimSettings, World};
use sim::game_match::Phase;
use sim::parity::Cmd;
use std::time::Instant;

use crate::settings::{start_pose, Settings};
use crate::ui::Screen;
use crate::update::InMatch;

#[derive(Resource)]
pub struct Game(pub World);

/// How long the last physics steps took (ms per step, smoothed).
#[derive(Resource, Default)]
pub struct StepTime(pub f32);

/// Bumped each time the World is replaced, so the views know to remake themselves.
#[derive(Resource, Default)]
pub struct WorldGen(pub u32);

/// The driver's command, read each frame and applied at each step, and whether it's slow mode.
#[derive(Resource, Default)]
pub struct Driver(pub Cmd, pub bool);

/// What the match being played was started with
#[derive(Resource, Clone)]
pub struct MatchSetup {
    /// the robots in the match (js matchEntries: its robot, alliance, the AUTO start it asks for, who
    /// drives it), in the order the match makes them
    pub entries: Vec<(String, Alliance, String, sim::game::UnitSpec)>,
    /// which of them you drive (none: you watch the AIs)
    pub you: Option<usize>,
    /// your side (the camera's and the HUD's; with nobody yours, blue)
    pub alliance: Alliance,
    pub skip_auto: bool,
    /// AUTO with your robot standing still (settings auto "none")
    pub still_auto: bool,
    /// your HUMAN PLAYER throws by itself (settings hp "auto")
    pub hp_auto: bool,
}

impl MatchSetup {
    /// js matchEntries(settings): the robots in the match the settings ask for
    pub fn from_settings(s: &Settings) -> Self {
        let unit = |driver: &str, auto: &str, start: &str, skill: &str| sim::game::UnitSpec { driver: driver.into(), auto: auto.into(), start: start.into(), skill: skill.into() };
        // (you: your AUTO runs as its routine unless you drive it yourself or it stands still)
        let mine = |s: &Settings, start: &str| unit(if s.auto == "best" { "you" } else { "external" }, "best", start, "champs");
        let mut entries = Vec::new();
        let mut you = None;
        let mut alliance = s.alliance();
        match s.mode.as_str() {
            "3v3" => {
                alliance = Alliance::Blue;
                for (i, sl) in s.slots.iter().enumerate() {
                    if sl.driver == "empty" { continue; }
                    let a = if i < 3 { Alliance::Blue } else { Alliance::Red };
                    if sl.driver == "you" { you = Some(entries.len()); alliance = a; entries.push((sl.robot.clone(), a, sl.start.clone(), mine(s, &sl.start))); }
                    else { entries.push((sl.robot.clone(), a, sl.start.clone(), unit(&sl.driver, "best", &sl.start, &sl.skill))); }
                }
            }
            mode => {
                you = Some(0);
                entries.push((s.robot.clone(), s.alliance(), s.start.clone(), mine(s, &s.start)));
                if mode == "1v1" {
                    let (routine, start) = sim::ai::opponent_auto(&s.opponent);
                    entries.push((s.opp_robot.clone(), sim::constants::other(s.alliance()), start.into(), unit(&s.opponent, routine, start, &s.opp_skill)));
                }
            }
        }
        MatchSetup { entries, you, alliance, skip_auto: s.auto == "skip", still_auto: s.auto == "none", hp_auto: s.hp == "auto" }
    }
}

/// What the screens ask of the game (js ui.js handlers: onStart, onRestart, onResume, onMenu)
#[derive(Message, Clone, Copy, PartialEq, Eq, Debug)]
pub enum GameCmd { Start, Restart, Resume, Pause, ToMenu, ToPits }

/// The match a Start begins: Road to Einstein's match you're about to play (the pits set
/// `Campaign::playing` before they ask for the Start), or else the one the settings ask for. (It's
/// worked out here, from the campaign as it is when the Start is read, rather than handed over in a
/// resource the pits insert: an inserted resource only lands at the schedule's next sync point, and
/// the pits and this system aren't ordered, so a Start read in the same frame found nothing and
/// began the settings' match: a practice match with only you on the field.)
pub fn start_setup(camp: Option<&crate::campaign::Campaign>, s: &Settings) -> MatchSetup {
    match camp.and_then(|c| c.playing.as_ref().map(|n| c.setup(n, s))) {
        Some(m) => m,
        None => MatchSetup::from_settings(s),
    }
}

/// The field and its FUEL, and the robots of `setup` (none behind the menus)
pub fn new_world(setup: Option<&MatchSetup>) -> World {
    let (robots, units) = match setup {
        Some(m) => {
            // (a team's own AUTO or a plan starts where its AUTO says: js startPose; you, driving your
            // AUTO yourself or standing still, where you picked)
            let robots = m.entries.iter().enumerate().map(|(i, (key, a, start, u))| {
                let pose = if Some(i) == m.you && u.driver == "external" { start_pose(key, start, *a) } else { [f64::NAN; 3] };
                (key.clone(), *a, pose)
            }).collect();
            (robots, m.entries.iter().map(|e| e.3.clone()).collect())
        }
        None => (Vec::new(), Vec::new()),
    };
    let settings = SimSettings {
        seed: rand_seed(),
        // (both throw at their HUBS while active; yours as the hp setting says, below)
        human_players: setup.is_some(),
        preload: if setup.is_some() { 8 } else { 0 },
        robots,
        aim_truth: false,
        units,
    };
    let mut w = World::new(sim::WorldData::bundled(), &settings);
    if let Some(m) = setup {
        w.match_.player = m.alliance;
        w.you = m.you;
        // (js createGame humanDriven: you drive it; its climber is yours to work, in TELEOP)
        // (and through AUTO too when you drive it yourself, its unit external: 1678's lid yours then)
        let drive_auto = m.you.is_some_and(|i| m.entries[i].3.driver == "external");
        if let Some(r) = w.mine_mut() { r.human_driven = true; r.human_auto = drive_auto; }
        // (js createGame: your HUMAN PLAYER throws by itself unless you've set it to manual, or
        // nobody on your ALLIANCE is driving)
        w.hps[sim::game_match::ai(m.alliance)].auto = m.hp_auto || m.you.is_none();
    }
    w
}

fn rand_seed() -> u32 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.subsec_nanos() ^ d.as_secs() as u32).unwrap_or(1)
}

pub struct GamePlugin;

impl Plugin for GamePlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(Game(new_world(None)))
            .insert_resource(Time::<Fixed>::from_seconds(PHYSICS_DT))
            .init_resource::<StepTime>()
            .init_resource::<Driver>()
            .init_resource::<WorldGen>()
            .add_message::<GameCmd>()
            .add_systems(FixedUpdate, step.run_if(in_state(Screen::Playing)))
            .add_systems(Update, (drive.run_if(in_state(Screen::Playing)), keys, commands, in_match).chain());
    }
}

pub(crate) fn step(mut game: ResMut<Game>, driver: Res<Driver>, setup: Option<Res<MatchSetup>>, mut st: ResMut<StepTime>) {
    let t = Instant::now();
    let w = &mut game.0;
    // (your command; in AUTO your routine's, unless you drive AUTO yourself or stand still)
    let still = setup.as_ref().is_some_and(|s| s.still_auto) && w.match_.phase == Phase::Auto;
    if let Some(r) = w.mine_mut() { r.cmd = if still { Cmd::default() } else { driver.0 }; }
    w.step(&mut |_, _| {});
    // (frameGame runs every second step, as the headless game and the parity traces run it)
    if w.steps % 2 == 0 { w.frame(2.0 * PHYSICS_DT); }
    // "skip" goes from AUTO straight to where TELEOP is decided
    if setup.is_some_and(|s| s.skip_auto) && w.match_.phase == Phase::Auto {
        w.match_.go(Phase::AutoGap);
        w.match_.phase_time = TIMING::autoGap;
    }
    let ms = t.elapsed().as_secs_f32() * 1000.0;
    st.0 = if st.0 == 0.0 { ms } else { st.0 * 0.95 + ms * 0.05 };
}

/// js input.js deadband
fn deadband(v: f32, d: f32) -> f32 {
    let a = v.abs();
    if a < d { 0.0 } else { v.signum() * (a - d) / (1.0 - d) }
}

/// js main.js driverCommand: the sticks (or keys) to a field-relative command
fn drive(
    keys: Res<ButtonInput<KeyCode>>,
    pads: Query<&Gamepad>,
    rig: Res<crate::camera::CameraRig>,
    game: Res<Game>,
    mut driver: ResMut<Driver>,
) {
    let (mut lx, mut ly, mut rx, mut lt, mut slow) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, false);
    // (js input.js: the right trigger or Space shoots, the right bumper or R passes, the left
    // bumper or F ejects)
    let (mut rt, mut rb, mut lb) = (0.0f32, false, false);
    for pad in &pads {
        let (x, y) = (deadband(pad.get(GamepadAxis::LeftStickX).unwrap_or(0.0), 0.1), deadband(pad.get(GamepadAxis::LeftStickY).unwrap_or(0.0), 0.1));
        let r = deadband(pad.get(GamepadAxis::RightStickX).unwrap_or(0.0), 0.1);
        let t = pad.get(GamepadButton::LeftTrigger2).unwrap_or(0.0);
        if x != 0.0 || y != 0.0 || r != 0.0 || t > 0.0 {
            // (Bevy's stick y is up-positive; the browser's is down-positive)
            (lx, ly, rx, lt) = (x, -y, r, t);
        }
        slow |= pad.pressed(GamepadButton::LeftThumb);
        rt = rt.max(pad.get(GamepadButton::RightTrigger2).unwrap_or(0.0));
        rb |= pad.pressed(GamepadButton::RightTrigger);
        lb |= pad.pressed(GamepadButton::LeftTrigger);
    }
    let k = |c: &[KeyCode]| keys.any_pressed(c.iter().copied());
    let kx = k(&[KeyCode::KeyD]) as i32 - k(&[KeyCode::KeyA]) as i32;
    let ky = k(&[KeyCode::KeyS]) as i32 - k(&[KeyCode::KeyW]) as i32;
    let kr = k(&[KeyCode::KeyL, KeyCode::ArrowRight, KeyCode::KeyE]) as i32 - k(&[KeyCode::KeyJ, KeyCode::ArrowLeft, KeyCode::KeyQ]) as i32;
    if kx != 0 || ky != 0 {
        let m = ((kx * kx + ky * ky) as f32).sqrt();
        (lx, ly) = (kx as f32 / m, ky as f32 / m);
    }
    if kr != 0 { rx = kr as f32; }
    if k(&[KeyCode::ShiftLeft, KeyCode::ShiftRight]) { lt = 1.0; }
    slow |= k(&[KeyCode::KeyX]);
    if k(&[KeyCode::Space]) { rt = 1.0; }
    rb |= k(&[KeyCode::KeyR]);
    lb |= k(&[KeyCode::KeyF]);

    let Some(r) = game.0.mine() else { return };
    let (max_speed, max_omega) = (r.max_speed, r.max_omega);
    let (mut up, mut right) = (-ly as f64, lx as f64);
    let mag = up.hypot(right).min(1.0);
    if mag > 0.0 { up *= mag; right *= mag; }
    let scale = if slow { 0.4 } else { 1.0 };
    // (js CameraRig.driveForward: away from the camera; from the driver station, downfield)
    let rp = game.0.physics.bodies.get(r.body).map(|b| b.translation());
    let f = rig.drive_forward(rp);
    let (fx, fz) = (f.x as f64, f.y as f64);
    let rx = rx as f64;
    *driver = Driver(Cmd {
        vx: (fx * up - fz * right) * max_speed * scale,
        vz: (fz * up + fx * right) * max_speed * scale,
        omega: -rx.signum() * rx * rx * max_omega * if slow { 0.5 } else { 1.0 },
        intake: lt > 0.3,
        shoot: rt > 0.3,
        pass: rb,
        outtake: lb,
        ..Default::default()
    }, slow);
}

/// In a match: Esc / Menu pauses, Backspace / View restarts
fn keys(keys: Res<ButtonInput<KeyCode>>, pads: Query<&Gamepad>, screen: Res<State<Screen>>, mut cmds: MessageWriter<GameCmd>, mut game: ResMut<Game>) {
    if *screen.get() != Screen::Playing { return }
    // your HUMAN PLAYER (js input.js: X or G opens / closes the CHUTE DOOR, Y or H held throws)
    let hp = &mut game.0.hp_controls;
    hp.toggle_door |= keys.just_pressed(KeyCode::KeyG) || pads.iter().any(|p| p.just_pressed(GamepadButton::West));
    hp.throw_held = keys.pressed(KeyCode::KeyH) || pads.iter().any(|p| p.pressed(GamepadButton::North));
    // your robot's climber (js main.js: C or A raises it or lowers it, in TELEOP, and in AUTO when
    // you drive that yourself; 1678's lid with it)
    if keys.just_pressed(KeyCode::KeyC) || pads.iter().any(|p| p.just_pressed(GamepadButton::South)) {
        let (teleop, auto) = (game.0.match_.is_teleop(), game.0.match_.is_auto());
        if let Some(r) = game.0.mine_mut() { if r.climber.is_some() && (teleop || (auto && r.human_auto)) { r.toggle_climber(); } }
    }
    if keys.just_pressed(KeyCode::Escape) || pads.iter().any(|p| p.just_pressed(GamepadButton::Start)) { cmds.write(GameCmd::Pause); }
    if keys.just_pressed(KeyCode::Backspace) || pads.iter().any(|p| p.just_pressed(GamepadButton::Select)) { cmds.write(GameCmd::Restart); }
}

/// js main.js startMatch / onResume / onMenu
pub fn commands(
    mut cmds: MessageReader<GameCmd>,
    mut commands: Commands,
    mut game: ResMut<Game>,
    mut world_gen: ResMut<WorldGen>,
    settings: Res<Settings>,
    setup: Option<Res<MatchSetup>>,
    mut camp: Option<ResMut<crate::campaign::Campaign>>,
    mut next: ResMut<NextState<Screen>>,
    mut driver: ResMut<Driver>,
) {
    for c in cmds.read() {
        match c {
            GameCmd::Start | GameCmd::Restart => {
                let m = match (&setup, c) {
                    (Some(s), GameCmd::Restart) => (**s).clone(),
                    _ => start_setup(camp.as_deref(), &settings),
                };
                game.0 = new_world(Some(&m));
                commands.insert_resource(m);
                world_gen.0 += 1;
                *driver = Driver::default();
                next.set(Screen::Playing);
            }
            GameCmd::Resume => next.set(Screen::Playing),
            GameCmd::Pause => next.set(Screen::Paused),
            GameCmd::ToMenu | GameCmd::ToPits => {
                // (Road to Einstein: the match you finished goes into the season; one left from the
                // pause menu doesn't count, and you're back in the pits to play it)
                let mut pits = false;
                if let Some(cp) = camp.as_mut() {
                    if cp.playing.is_some() {
                        if *c == GameCmd::ToPits && game.0.match_.over() { cp.record(&game.0); }
                        cp.playing = None;
                        pits = true;
                    }
                }
                game.0 = new_world(None);
                commands.remove_resource::<MatchSetup>();
                world_gen.0 += 1;
                next.set(if pits { Screen::Pits } else { Screen::Menu });
            }
        }
    }
}

/// An update waits while a match is being played; the results come up when it's over.
fn in_match(game: Res<Game>, screen: Res<State<Screen>>, mut m: ResMut<InMatch>, mut next: ResMut<NextState<Screen>>) {
    let s = *screen.get();
    let on = matches!(s, Screen::Playing | Screen::Paused) && !game.0.match_.over();
    if m.0 != on { m.0 = on; }
    if s == Screen::Playing && game.0.match_.over() { next.set(Screen::Results); }
}

#[cfg(test)]
mod tests {
    //! A Road to Einstein match started the way the pits start it (the campaign told what you're
    //! playing and a Start asked for in the same frame) is the campaign's match, not the settings'
    //! practice; the other modes still start their own; the result goes back into the season.
    use super::*;
    use crate::campaign::{Campaign, Next};
    use bevy::ecs::schedule::ScheduleBuildSettings;
    use bevy::state::app::StatesPlugin;
    use campaign::season::{Difficulty, Length};

    /// the pits' PLAY (ui/campaign.rs input), once
    fn press_play(mut camp: ResMut<Campaign>, settings: Res<Settings>, mut cmds: MessageWriter<GameCmd>, mut done: Local<bool>) {
        if *done { return }
        *done = true;
        let n = camp.next();
        camp.play(n, &settings);
        cmds.write(GameCmd::Start);
    }

    /// The game's commands system in an app, with Update's sync points left out (so nothing the
    /// systems queue lands before the next frame) and `pits` run first in the frame
    fn app(settings: Settings, camp: Option<Campaign>, pits: bool) -> App {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, StatesPlugin))
            .init_state::<Screen>()
            .add_message::<GameCmd>()
            .insert_resource(settings)
            .insert_resource(Game(new_world(None)))
            .init_resource::<WorldGen>()
            .init_resource::<Driver>();
        app.edit_schedule(Update, |s| { s.set_build_settings(ScheduleBuildSettings { auto_insert_apply_deferred: false, ..default() }); });
        if let Some(c) = camp { app.insert_resource(c); }
        if pits { app.add_systems(Update, (press_play, commands).chain()); } else { app.add_systems(Update, commands); }
        app
    }

    fn keys(w: &World) -> Vec<(String, Alliance)> { w.robots.iter().map(|r| (r.key.clone(), r.alliance)).collect() }

    #[test]
    fn a_campaign_match_has_its_scheduled_teams() {
        for lite in [false, true] {
            let settings = Settings { camp_lite: lite, ..Settings::default() };
            assert_eq!(settings.mode, "practice");
            let mut app = app(settings.clone(), Some(Campaign::new(7, Difficulty::Standard, Length::Short, "Test Team", "2910")), true);
            app.update();
            app.update();
            let camp = app.world().resource::<Campaign>();
            let Some(Next::Qual(i)) = camp.playing.clone() else { panic!("not playing a qualification match: {:?}", camp.playing) };
            let e = camp.season.event();
            let (red, blue) = camp.on_field(&Next::Qual(i), lite);
            let want: Vec<(String, Alliance)> = red.iter().map(|&t| (e.team(t).robot.clone(), Alliance::Red)).chain(blue.iter().map(|&t| (e.team(t).robot.clone(), Alliance::Blue))).collect();
            let w = &app.world().resource::<Game>().0;
            assert_eq!(keys(w), want, "the robots on the field");
            assert_eq!(w.robots.len(), if lite { 2 } else { 6 });
            // (you drive yours, on your side; the others are AI teams at their skills)
            let you = w.you.expect("you're in the match");
            let mine = red.iter().chain(blue.iter()).position(|&t| t == 0).unwrap();
            assert_eq!(you, mine);
            assert_eq!(w.match_.player, if red.contains(&0) { Alliance::Red } else { Alliance::Blue });
            let m = app.world().resource::<MatchSetup>();
            for (k, (_, _, _, u)) in m.entries.iter().enumerate() {
                if k == you { assert_eq!(u.driver, "you"); } else { assert!(["scorer", "defense", "hybrid"].contains(&u.driver.as_str()), "{}", u.driver); }
            }
            assert_eq!(*app.world().resource::<State<Screen>>().get(), Screen::Playing);

            // the match over and on to the pits: its result in the season
            app.world_mut().resource_mut::<Game>().0.match_.go(sim::game_match::Phase::Done);
            app.world_mut().write_message(GameCmd::ToPits);
            app.update();
            app.update();
            let camp = app.world().resource::<Campaign>();
            assert!(camp.playing.is_none());
            assert!(camp.season.event().quals[i].result.is_some(), "the match recorded");
            assert!(camp.after.is_some(), "the coach's word on it");
            assert_eq!(*app.world().resource::<State<Screen>>().get(), Screen::Pits);
            assert!(app.world().resource::<Game>().0.robots.is_empty());
        }
    }

    #[test]
    fn the_other_modes_start_their_own_matches() {
        let start = |s: Settings, camp: Option<Campaign>| {
            let mut app = app(s, camp, false);
            app.world_mut().write_message(GameCmd::Start);
            app.update();
            app.update();
            keys(&app.world().resource::<Game>().0)
        };
        let practice = Settings::default();
        assert_eq!(start(practice.clone(), None), vec![("2910".to_string(), Alliance::Blue)]);
        // (a season you've left for the menu doesn't take over a practice match)
        assert_eq!(start(practice.clone(), Some(Campaign::new(7, Difficulty::Standard, Length::Short, "Test Team", "1678"))).len(), 1);
        let one = Settings { mode: "1v1".into(), ..Settings::default() };
        assert_eq!(start(one, None), vec![("2910".to_string(), Alliance::Blue), ("4414".to_string(), Alliance::Red)]);
        let three = Settings { mode: "3v3".into(), ..Settings::default() };
        assert_eq!(start(three, None).len(), 6);
    }
}
