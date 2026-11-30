//! Draws the game: every FUEL where the sim has it, and each robot as its colliders (its bumpers in
//! its alliance's color) until the robots' CAD models come over.

use bevy::prelude::*;
use rapier3d::prelude::ColliderHandle;
use sim::constants::Alliance;

use bevy::asset::RenderAssetUsages;
use bevy::mesh::MeshTag;
use bevy::pbr::ExtendedMaterial;
use bevy::render::storage::ShaderBuffer;

use crate::field::collider_mesh;
use crate::materials::{FuelDent, FuelDentMaterial};
use crate::game::{Game, WorldGen};
use crate::robot_model::{self, AssetDir, RobotModel};

pub struct DrawPlugin;

impl Plugin for DrawPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<FieldDents>()
            .add_systems(Startup, setup)
            .add_systems(FixedUpdate, field_dents.after(crate::game::step))
            .add_systems(PostUpdate, (respawn, sync, hide_boxes).chain());
    }
}

/// A FUEL's view: where it is (its child, FuelSkin, turned as it's turned, and its MeshTag its
/// index: where its dents are in the dent material's buffer); squeezed: drawn by the finer mesh and
/// the dent material
#[derive(Component)]
struct FuelView { i: usize, skin: Entity, squeezed: bool }
#[derive(Component)]
struct FuelSkin;

/// js fuel.js DENT_F: a contact the physics pushed a FUEL with at least this (N) is drawn, the
/// foam's dent there then 1.5 mm, about the least that shows
const DENT_F: f32 = 11.0;

/// js fuel.js foamDent: how far a FUEL's foam gives (m, at one contact) pushed with F (N): the plate
/// test's curve (FUEL: F(x) = k0 xc (e^(x / xc) - 1) squeezed x between two plates), each of its two
/// contacts denting half of x; the most drawn, 0.6 R
fn foam_dent(f: f32) -> f32 {
    use sim::constants::FUEL;
    let (k0, xc, r) = (FUEL::springRate0 as f32, FUEL::stiffen as f32, FUEL::radius as f32);
    if f > 0.0 { (r * 0.6).min(xc / 2.0 * (1.0 + f / (k0 * xc)).ln()) } else { 0.0 }
}

/// js fuel.js _contactDents: the FIELD's FUEL dented where the physics pushes on them (drawn only):
/// per FUEL, its contacts pushed harder than DENT_F over a step, [nx, ny, nz, w] each (the world
/// normal from its center toward the contact, the patch's distance from the center), the deepest
/// four, gathered over the steps since it was last drawn (a bounce's one-step push is drawn for a
/// frame); a sleeping one's stay as they were (it's at rest as it was pressed)
#[derive(Resource, Default)]
struct FieldDents { csq: Vec<Vec<[f32; 4]>>, shown: bool }

fn add_dent(p: &mut Vec<[f32; 4]>, n: Vec3, d: f32) {
    let w = sim::constants::FUEL::radius as f32 - d - 0.001;
    if p.len() < 4 { p.push([n.x, n.y, n.z, w]); return }
    let k = (0..4).fold(0, |k, j| if p[j][3] > p[k][3] { j } else { k });
    if p[k][3] > w { p[k] = [n.x, n.y, n.z, w]; }
}

fn field_dents(game: Res<Game>, mut fd: ResMut<FieldDents>) {
    let w = &game.0;
    let n = w.fuel.balls.len();
    if fd.csq.len() != n { fd.csq = vec![Vec::new(); n]; }
    let ph = &w.physics;
    // (moving: its contacts were solved this step; asleep, they're as they were; not in play, none)
    let awake = |i: usize| ph.bodies.get(w.fuel.balls[i].body).is_some_and(|b| b.is_enabled() && !b.is_sleeping());
    let gone = |i: usize| ph.bodies.get(w.fuel.balls[i].body).is_none_or(|b| !b.is_enabled());
    if fd.shown {
        for i in 0..n { if !fd.csq[i].is_empty() && (awake(i) || gone(i)) { fd.csq[i].clear(); } }
        fd.shown = false;
    }
    let dt = sim::constants::PHYSICS_DT as f32;
    // (each FUEL's collider -> its index)
    let mut idx: std::collections::HashMap<ColliderHandle, usize> = std::collections::HashMap::with_capacity(n);
    for (i, b) in w.fuel.balls.iter().enumerate() { idx.insert(b.col, i); }
    for pair in ph.narrow_phase.contact_pairs() {
        let a = idx.get(&pair.collider1).copied().filter(|&i| awake(i));
        let b = idx.get(&pair.collider2).copied().filter(|&i| awake(i));
        if a.is_none() && b.is_none() { continue }
        // (each manifold (a face of the field's mesh, say): how hard it pushed over the step, along
        // its normal, which points from collider1 toward collider2)
        for mf in pair.solver_manifolds() {
            let j: f32 = mf.points.iter().map(|p| p.data.impulse).sum();
            if j / dt < DENT_F { continue }
            let d = foam_dent(j / dt);
            let nv = mf.data.normal;
            if let Some(a) = a { add_dent(&mut fd.csq[a], nv, d); }
            if let Some(b) = b { add_dent(&mut fd.csq[b], -nv, d); }
        }
    }
}

/// One of robot `.1`'s colliders, drawn (until its model is in)
#[derive(Component)]
struct PartView(ColliderHandle, usize);

#[derive(Resource)]
struct Looks {
    fuel: (Handle<Mesh>, Handle<StandardMaterial>),
    /// a squeezed FUEL's: a finer mesh (a dent of a few mm is lost between a coarse sphere's
    /// vertices, 2 cm apart), the dent material and its buffer (4 patches a FUEL, by its index)
    dent: (Handle<Mesh>, Handle<FuelDentMaterial>, Handle<ShaderBuffer>),
    blue: Handle<StandardMaterial>,
    red: Handle<StandardMaterial>,
    frame: Handle<StandardMaterial>,
    wheel: Handle<StandardMaterial>,
    part: Handle<StandardMaterial>,
}

#[allow(clippy::too_many_arguments)]
fn setup(mut commands: Commands, game: Res<Game>, mut meshes: ResMut<Assets<Mesh>>, mut mats: ResMut<Assets<StandardMaterial>>, mut dent_mats: ResMut<Assets<FuelDentMaterial>>, mut buffers: ResMut<Assets<ShaderBuffer>>, mut images: ResMut<Assets<Image>>, fonts: Res<crate::ui::Fonts>) {
    let r = game.0.data.fuel.body.radius;
    // (js fuelSkin.js fuelMaterial: the molded skin, vivid and only a little glossy)
    let skin = fuel_skin(&mut commands, &mut images, &fonts);
    let fuel_mat = mats.add(StandardMaterial {
        base_color_texture: Some(skin), perceptual_roughness: 0.55, reflectance: 0.4, clearcoat: 0.25, clearcoat_perceptual_roughness: 0.4, ..default()
    });
    // (the dents: room for every FUEL's four, none to start: a plane beyond the ball)
    let n = game.0.fuel.balls.len().max(1);
    let dents = buffers.add(ShaderBuffer::new(vec![[0.0f32, 1.0, 0.0, 1.0]; 4 * n], RenderAssetUsages::RENDER_WORLD | RenderAssetUsages::MAIN_WORLD));
    let base = mats.get(&fuel_mat).cloned().unwrap_or_default();
    let dent_mat = dent_mats.add(ExtendedMaterial { base, extension: FuelDent { dents: dents.clone() } });
    let fine = meshes.add(Sphere::new(r).mesh().uv(32, 24));
    let mut m = |c: Color, rough: f32| mats.add(StandardMaterial { base_color: c, perceptual_roughness: rough, ..default() });
    commands.insert_resource(Looks {
        dent: (fine, dent_mat, dents),
        // (24 x 12: round at any distance it's seen from, and its ~500 drawn again into each
        // shadow cascade: the triangles count)
        fuel: (meshes.add(Sphere::new(r).mesh().uv(24, 12)), fuel_mat),
        blue: m(Color::srgb(0.10, 0.25, 0.85), 0.8),
        red: m(Color::srgb(0.85, 0.12, 0.10), 0.8),
        frame: m(Color::srgb(0.55, 0.57, 0.60), 0.4),
        wheel: m(Color::srgb(0.05, 0.05, 0.05), 0.9),
        part: m(Color::srgb(0.30, 0.32, 0.35), 0.6),
    });
}

/// js fuelSkin.js fuelTexture: FUEL's skin, wrapped round it (longitude across, latitude down): the
/// lemon yellow of the official ball, its molding's mid seam, a black print on one side and a date
/// code on the other, so its spin shows from any side. Drawn once, by a UI into a texture.
fn fuel_skin(commands: &mut Commands, images: &mut Assets<Image>, fonts: &crate::ui::Fonts) -> Handle<Image> {
    use crate::ui::Face;
    use bevy::camera::RenderTarget;
    let (w, h) = (512.0, 256.0);
    let image = images.add(Image::new_target_texture(w as u32, h as u32, bevy::render::render_resource::TextureFormat::Rgba8UnormSrgb, None));
    let cam = commands.spawn((
        Camera2d,
        Camera { order: -20, clear_color: ClearColorConfig::Custom(Color::srgb_u8(0xe9, 0xce, 0x02)), ..default() },
        RenderTarget::Image(image.clone().into()),
    )).id();
    // (its camera keeps drawing: stopped after its first frames, a slow first load could leave the
    // skin undrawn, and a 512 x 256 UI is next to nothing)
    let ink = Color::srgb_u8(0x16, 0x16, 0x16);
    // (a line of text centered on (cx, cy))
    let line = |s: &'static str, size: f32, weight: u16, cx: f32, cy: f32| {
        (Node { position_type: PositionType::Absolute, left: Val::Px(cx - 128.0), top: Val::Px(cy - size * 0.62), width: Val::Px(256.0), justify_content: JustifyContent::Center, ..default() },
         children![fonts.text(s, Face::Barlow(weight), size, ink)])
    };
    commands.spawn((Node { width: Val::Percent(100.0), height: Val::Percent(100.0), ..default() }, UiTargetCamera(cam))).with_children(|p| {
        p.spawn((Node { position_type: PositionType::Absolute, left: Val::Px(0.0), top: Val::Px(h / 2.0 - 1.5), width: Val::Percent(100.0), height: Val::Px(3.0), ..default() }, BackgroundColor(Color::srgb_u8(0xc4, 0xa9, 0x00))));
        p.spawn(line("FUEL", 38.0, 800, w * 0.25, h * 0.39));
        p.spawn(line("REBUILT 2026", 21.0, 700, w * 0.25, h * 0.6));
        p.spawn(line("026", 17.0, 700, w * 0.75, h * 0.44));
    });
    image
}


/// At the start and after a restart (a new World), make the views of its bodies.
fn respawn(
    mut commands: Commands,
    game: Res<Game>,
    world_gen: Res<WorldGen>,
    mut made: Local<Option<u32>>,
    looks: Res<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    fuel: Query<Entity, With<FuelView>>,
    parts: Query<Entity, With<PartView>>,
    models: Query<Entity, (With<RobotModel>, Without<crate::showcase::Showcase>)>,
    assets: Res<AssetServer>,
    dir: Res<AssetDir>,
) {
    if *made == Some(world_gen.0) { return }
    *made = Some(world_gen.0);
    let w = &game.0;
    for e in fuel.iter().chain(parts.iter()).chain(models.iter()) { commands.entity(e).despawn(); }
    for i in 0..w.fuel.balls.len() {
        let skin = commands.spawn((Mesh3d(looks.fuel.0.clone()), MeshMaterial3d(looks.fuel.1.clone()), Transform::default(), FuelSkin, MeshTag::new(i as u32))).id();
        commands.spawn((Transform::default(), Visibility::default(), FuelView { i, skin, squeezed: false })).add_child(skin);
    }
    for (i, r) in w.robots.iter().enumerate() {
        robot_model::spawn(&mut commands, &assets, &dir, i, &r.key);
        let body = &w.physics.bodies[r.body];
        for &h in body.colliders() {
            let c = &w.physics.colliders[h];
            let Some(mesh) = collider_mesh(c.shape().as_typed_shape()) else { continue };
            let mat = if h == r.bumper {
                if r.alliance == Alliance::Blue { looks.blue.clone() } else { looks.red.clone() }
            } else if h == r.frame {
                looks.frame.clone()
            } else if c.shape().as_ball().is_some() {
                looks.wheel.clone()
            } else {
                looks.part.clone()
            };
            commands.spawn((Mesh3d(meshes.add(mesh)), MeshMaterial3d(mat), Transform::default(), PartView(h, i)));
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn sync(
    game: Res<Game>,
    looks: Res<Looks>,
    mut field_dents: ResMut<FieldDents>,
    mut buffers: ResMut<Assets<ShaderBuffer>>,
    mut commands: Commands,
    mut fuel: Query<(&mut FuelView, &mut Transform, &mut Visibility), (Without<PartView>, Without<FuelSkin>)>,
    mut skins: Query<&mut Transform, (With<FuelSkin>, Without<FuelView>, Without<PartView>)>,
    mut parts: Query<(&PartView, &mut Transform), (Without<FuelView>, Without<FuelSkin>)>,
    mut last: Local<Vec<[f32; 16]>>,
) {
    let w = &game.0;
    let n = w.fuel.balls.len();
    // what presses each FUEL (js fuel.js sync): a physical robot's mechanisms (its rollers, surfaces
    // and the FUEL in its ball path on each other: Physical::squash), a generic robot's hopper (its
    // walls and the other FUEL in it: Hopper::touch_patches) and, on the FIELD, what the physics
    // pushed it with (field_dents); the deepest four, in world space ([nx, ny, nz, w])
    let mut press: Vec<Vec<[f32; 4]>> = vec![Vec::new(); n];
    // (a generic robot's FUEL are in its hopper, in its frame, not bodies: drawn where it holds them)
    let mut held: std::collections::HashMap<usize, (Vec3, Quat)> = std::collections::HashMap::new();
    for r in &w.robots {
        let Some(b) = w.physics.bodies.get(r.body) else { continue };
        let (bt, bq) = (b.translation(), *b.rotation());
        if let Some(p) = &r.phys {
            for (i, list) in p.physical().squash(&w.fuel) {
                if i < n { press[i].extend(list.iter().map(|q| [q[0] as f32, q[1] as f32, q[2] as f32, q[3] as f32])); }
            }
        }
        let Some(g) = &r.generic else { continue };
        for e in &g.hopper.list {
            held.insert(e.b, (bt + bq * Vec3::new(e.p[0] as f32, e.p[1] as f32, e.p[2] as f32), bq));
            if e.b >= n { continue }
            let (t, k) = g.hopper.touch_patches(e);
            // (as the others: dents under 1.5 mm, about the least that shows, aren't drawn)
            for j in (0..k).filter(|&j| sim::constants::FUEL::radius as f32 - t[4 * j + 3] >= 0.0015) {
                let nv = bq * Vec3::new(t[4 * j], t[4 * j + 1], t[4 * j + 2]);
                press[e.b].push([nv.x, nv.y, nv.z, t[4 * j + 3]]);
            }
        }
    }
    if field_dents.csq.len() == n {
        for (i, c) in field_dents.csq.iter().enumerate() { if !c.is_empty() && !held.contains_key(&i) { press[i].extend_from_slice(c); } }
    }
    field_dents.shown = true;
    if last.len() != n { *last = vec![[0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0]; n]; }
    let mut changed = false;
    for (mut f, mut t, mut v) in &mut fuel {
        let Ok(mut skin) = skins.get_mut(f.skin) else { continue };
        let i = f.i;
        let rot = if let Some(&(p, q)) = held.get(&i) {
            if *v != Visibility::Inherited { *v = Visibility::Inherited; }
            *t = Transform::from_translation(p);
            skin.rotation = q;
            Some(q)
        } else if let Some(b) = w.fuel.balls.get(i).and_then(|b| w.physics.bodies.get(b.body)) {
            let show = b.is_enabled() && b.translation().y > -1.0;
            let want = if show { Visibility::Inherited } else { Visibility::Hidden };
            if *v != want { *v = want; }
            *t = Transform::from_translation(b.translation());
            skin.rotation = *b.rotation();
            show.then_some(*b.rotation())
        } else { None };
        // squeezed: the finer mesh and the dent material, its patches in its own frame
        let mut list = if rot.is_some() && i < n { std::mem::take(&mut press[i]) } else { Vec::new() };
        if list.len() > 4 { list.sort_by(|p, q| p[3].total_cmp(&q[3])); list.truncate(4); }
        let squeezed = !list.is_empty();
        if squeezed != f.squeezed {
            f.squeezed = squeezed;
            if squeezed {
                commands.entity(f.skin).remove::<MeshMaterial3d<StandardMaterial>>().insert((Mesh3d(looks.dent.0.clone()), MeshMaterial3d(looks.dent.1.clone())));
            } else {
                commands.entity(f.skin).remove::<MeshMaterial3d<FuelDentMaterial>>().insert((Mesh3d(looks.fuel.0.clone()), MeshMaterial3d(looks.fuel.1.clone())));
            }
        }
        if squeezed && i < n {
            let qi = rot.unwrap_or(Quat::IDENTITY).inverse();
            let mut row = [0.0f32; 16];
            for j in 0..4 {
                let p = list.get(j).copied().unwrap_or([0.0, 1.0, 0.0, 1.0]);
                let nv = if j < list.len() { qi * Vec3::new(p[0], p[1], p[2]) } else { Vec3::Y };
                row[4 * j..4 * j + 4].copy_from_slice(&[nv.x, nv.y, nv.z, p[3]]);
            }
            if row != last[i] { last[i] = row; changed = true; }
        }
    }
    if changed {
        if let Some(mut buf) = buffers.get_mut(&looks.dent.2) {
            if let Some(dst) = buf.cast_slice_mut::<f32>() {
                for (i, r) in last.iter().enumerate() { if 16 * i + 16 <= dst.len() { dst[16 * i..16 * i + 16].copy_from_slice(r); } }
            }
        }
    }
    for (p, mut t) in &mut parts {
        let Some(c) = w.physics.colliders.get(p.0) else { continue };
        let pose = c.position();
        t.translation = pose.translation;
        t.rotation = pose.rotation;
    }
}

/// A robot whose model is in isn't drawn as its colliders.
fn hide_boxes(models: Query<&RobotModel>, mut parts: Query<(&PartView, &mut Visibility)>) {
    for (p, mut v) in &mut parts {
        let hide = models.iter().any(|m| m.robot == p.1 && m.ready);
        let want = if hide { Visibility::Hidden } else { Visibility::Inherited };
        if *v != want { *v = want; }
    }
}
