//! For checking a build without a person at it: with REBUILT_SHOT=<file.png> set, the game waits for
//! the field to load and the FUEL to settle, saves a screenshot there, and exits.
//! REBUILT_SHOT_COLLIDERS=1 shows the colliders in it (F1). REBUILT_SHOT_KEYS=KeyW,KeyE holds those
//! keys down the whole time (Bevy's KeyCode names), to see the robot driven.
//! REBUILT_SHOT_WAIT=<frames> waits that long after them (90 if unset). REBUILT_SHOT_FLOW
//! walks the screens first, in order: "practice" (open the Practice page), "settings", "start" (start
//! a match), "pause", "controls", "results" (end the match); Road to Einstein's "season" (its page),
//! "newseason" (a new season, into the pits), "pitsgo" (the pits' first button), "tab<n>" (a pits
//! tab), "simquals" / "simevent" (the event's qualification matches decided, or all of it), "topits".
//! REBUILT_BENCH=1 prints the mean frame time over the last half of the wait (what a change costs).
//! REBUILT_OFF=crowd,venue,truss,shadows,env,nature turns those off, to see what each costs.
//! REBUILT_SHOT_SIZE=<w>x<h> sizes the window (what a lower render resolution saves: DLSS's case).
//! REBUILT_SHOT_CUT=1 cuts the alliance wall nearest the camera away (cutaway.rs).
//! REBUILT_SHOT_EYE=<forward>,<up>,<right> looks at your robot from there (m, its frame; camera.rs).
//! REBUILT_SHOT_UNTIL=compact waits on after that until the robot runs its intake's rollers while it
//! feeds its shooter (6328 compacting).
//! When it takes the screenshot it prints the robots on the field and, in a season, the match being
//! played with its scheduled teams and how many of your qualification matches are recorded.

use bevy::prelude::*;
use bevy::render::view::screenshot::{save_to_disk, Screenshot, ScreenshotCaptured};

use crate::field::{ColliderView, FieldScene};
use crate::game::{Game, GameCmd};
use crate::ui::menu::{ControlsOpen, Menu, Page};

pub struct ShotPlugin;

impl Plugin for ShotPlugin {
    fn build(&self, app: &mut App) {
        if let Some(path) = std::env::var_os("REBUILT_SHOT") {
            app.insert_resource(Shot { path: path.into(), frames: 0, taken: false, t0: 0.0 })
                .add_systems(Update, (shoot, off, size))
                .add_systems(PreUpdate, hold_keys.after(bevy::input::InputSystems));
        }
    }
}

#[derive(Resource)]
struct Shot {
    path: std::path::PathBuf,
    frames: u32,
    taken: bool,
    t0: f32,
}

/// REBUILT_SHOT_SIZE: the window's size
fn size(mut windows: Query<&mut Window>, mut done: Local<bool>) {
    if *done { return }
    *done = true;
    let Some((w, h)) = std::env::var("REBUILT_SHOT_SIZE").ok().and_then(|v| { let (a, b) = v.split_once('x')?; Some((a.parse::<u32>().ok()?, b.parse::<u32>().ok()?)) }) else { return };
    for mut win in &mut windows { win.resolution.set_physical_resolution(w, h); }
}

/// REBUILT_OFF: the pieces to leave out
fn off(
    names: Query<(Entity, &Name)>,
    mut vis: Query<&mut Visibility>,
    truss: Query<Entity, With<crate::arena::TrussLight>>,
    mut suns: Query<&mut DirectionalLight>,
    cams: Query<Entity, With<Camera3d>>,
    mut commands: Commands,
) {
    let Ok(list) = std::env::var("REBUILT_OFF") else { return };
    let has = |k: &str| list.split(',').any(|x| x.trim() == k);
    let hide = |e: Entity, vis: &mut Query<&mut Visibility>| { if let Ok(mut v) = vis.get_mut(e) { if *v != Visibility::Hidden { *v = Visibility::Hidden; } } };
    for (e, n) in &names {
        let n = n.as_str();
        if (has("crowd") && (n == "venue-crowd" || n == "venue-people")) || (has("venue") && n.starts_with("venue")) { hide(e, &mut vis); }
    }
    if has("truss") { for e in &truss { hide(e, &mut vis); } }
    if has("shadows") { for mut s in &mut suns { if s.shadow_maps_enabled { s.shadow_maps_enabled = false; } } }
    if has("env") { for c in &cams { commands.entity(c).remove::<(bevy::light::EnvironmentMapLight, bevy::light::Skybox)>(); } }
}

#[allow(clippy::too_many_arguments)]
fn shoot(
    mut commands: Commands,
    mut shot: ResMut<Shot>,
    assets: Res<AssetServer>,
    field: Res<FieldScene>,
    mut views: Query<&mut Visibility, With<ColliderView>>,
    mut menu: ResMut<Menu>,
    mut cmds: MessageWriter<GameCmd>,
    mut controls: ResMut<ControlsOpen>,
    mut game: ResMut<Game>,
    time: Res<Time<Real>>,
    mut next_screen: ResMut<NextState<crate::ui::Screen>>,
    mut pits: ResMut<crate::ui::campaign::Pits>,
    mut camp: Option<ResMut<crate::campaign::Campaign>>,
) {
    if shot.taken || !assets.is_loaded_with_dependencies(&field.0) {
        return;
    }
    shot.frames += 1;
    let wait = std::env::var("REBUILT_SHOT_WAIT").ok().and_then(|v| v.parse().ok()).unwrap_or(90u32);
    let total = wait + 15 * std::env::var("REBUILT_SHOT_FLOW").map(|v| v.split(',').count() as u32).unwrap_or(0);
    if std::env::var("REBUILT_BENCH").is_ok() {
        if shot.frames == total - wait / 2 { shot.t0 = time.elapsed_secs(); }
        if shot.frames == total { eprintln!("bench: {:.1} ms a frame", (time.elapsed_secs() - shot.t0) * 1000.0 / (wait / 2) as f32); }
    }
    // (how it's going, every 30 frames: a slow machine's run shows where it's spending its time)
    if shot.frames % 30 == 0 { eprintln!("shot: frame {} at {:.1} s, {} steps", shot.frames, time.elapsed_secs(), game.0.steps); }
    if shot.frames == 1 && std::env::var("REBUILT_SHOT_COLLIDERS").is_ok_and(|v| v == "1") {
        for mut v in &mut views { *v = Visibility::Visible; }
    }
    // the screens to walk, one every 15 frames
    let flow: Vec<String> = std::env::var("REBUILT_SHOT_FLOW").map(|v| v.split(',').map(|x| x.trim().to_string()).collect()).unwrap_or_default();
    if shot.frames % 15 == 0 {
        if let Some(step) = flow.get((shot.frames / 15) as usize - 1) {
            match step.as_str() {
                "practice" => { menu.page = Page::Practice; menu.focus = 0; menu.dirty = true; }
                "season" => { menu.page = Page::Campaign; menu.focus = 0; menu.dirty = true; }
                // (a new Road to Einstein season, into the pits; then its first action: play)
                "newseason" => {
                    commands.insert_resource(crate::campaign::Campaign::new(7, campaign::season::Difficulty::Standard, if std::env::var("SHORT").is_ok() { campaign::season::Length::Short } else { campaign::season::Length::Full }, "The Rebuilders", &std::env::var("ROBOT").unwrap_or("2910".into())));
                    next_screen.set(crate::ui::Screen::Pits);
                }
                "pitsgo" => { pits.clicked = Some(0); }
                // (the pits' tabs; the event's qualification matches all decided, or the whole event)
                t if t.starts_with("tab") => { pits.show_tab(t[3..].parse().unwrap_or(0)); }
                "simquals" => if let Some(c) = camp.as_mut() { let e = c.season.event_mut(); let q = e.quals.len(); e.decide_quals_until(q, crate::campaign::ratings()); pits.refresh(); },
                "simevent" => if let Some(c) = camp.as_mut() { campaign::season::decide_all(c.season.event_mut(), crate::campaign::ratings()); pits.refresh(); },
                "topits" => { cmds.write(GameCmd::ToPits); }
                "settings" => { menu.page = Page::Settings; menu.focus = 0; menu.dirty = true; }
                "start" => { cmds.write(GameCmd::Start); }
                "pause" => { cmds.write(GameCmd::Pause); }
                "controls" => controls.0 = true,
                "results" => game.0.match_.go(sim::game_match::Phase::Done),
                _ => {}
            }
        }
    }
    if shot.frames < wait + 15 * flow.len() as u32 {
        return;
    }
    // REBUILT_SHOT_UNTIL=compact: then on until the robot the camera follows runs its intake's rollers
    // while it feeds its shooter (6328's compaction), for up to 600 frames more
    if std::env::var("REBUILT_SHOT_UNTIL").is_ok_and(|v| v == "compact") && shot.frames < wait + 15 * flow.len() as u32 + 600 {
        let w = &game.0;
        let r = w.mine().or(w.robots.first());
        if !r.is_some_and(|r| r.out.feeding > 0.0 && r.out.intake_speed > 0.0) { return; }
    }
    shot.taken = true;
    // (who's on the field, and the season's matches you've played: a scripted run's check)
    let w = &game.0;
    eprintln!("shot: robots {:?}, you {:?}", w.robots.iter().map(|r| format!("{} {:?}", r.key, r.alliance)).collect::<Vec<_>>(), w.you);
    if let Some(c) = camp.as_ref() {
        let e = c.season.event();
        let played = e.quals.iter().filter(|m| m.has(0) && m.result.is_some()).count();
        eprintln!("shot: season at {}: playing {:?}, your quals played {} of {}", e.name, c.playing, played, e.quals.iter().filter(|m| m.has(0)).count());
        if let Some(n) = c.playing.as_ref() {
            let (r, b) = c.on_field(n, c.lite);
            eprintln!("shot: scheduled red {:?} blue {:?}", r.iter().map(|&t| format!("{} {}", e.team(t).name, e.team(t).robot)).collect::<Vec<_>>(), b.iter().map(|&t| format!("{} {}", e.team(t).name, e.team(t).robot)).collect::<Vec<_>>());
        }
    }
    commands
        .spawn(Screenshot::primary_window())
        .observe(save_to_disk(shot.path.clone()))
        .observe(|_: On<ScreenshotCaptured>, mut exit: MessageWriter<AppExit>| {
            exit.write(AppExit::Success);
        });
}

fn hold_keys(mut keys: ResMut<ButtonInput<KeyCode>>) {
    let Ok(list) = std::env::var("REBUILT_SHOT_KEYS") else { return };
    for name in list.split(',') {
        let k = match name.trim() {
            "KeyW" => KeyCode::KeyW, "KeyA" => KeyCode::KeyA, "KeyS" => KeyCode::KeyS, "KeyD" => KeyCode::KeyD,
            "KeyQ" => KeyCode::KeyQ, "KeyE" => KeyCode::KeyE, "ShiftLeft" => KeyCode::ShiftLeft, "KeyX" => KeyCode::KeyX,
            "Space" => KeyCode::Space, "KeyR" => KeyCode::KeyR, "KeyF" => KeyCode::KeyF,
            _ => continue,
        };
        keys.press(k);
    }
}
