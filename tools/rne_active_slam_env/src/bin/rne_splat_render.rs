//! Renders a Gaussian-splat environment from a list of camera poses (for run videos).
//!
//! ```text
//! rne_splat_render MANIFEST POSES OUT_DIR [WIDTH HEIGHT FOV_Y_DEG] [--robot ROBOT.rne.robot.toml]
//!     [--robot-yaw-offset RAD] [--sensor-height M]
//! ```
//!
//! POSES: one camera per line, `eye_x eye_y eye_z target_x target_y target_z` in the
//! environment's RNE world frame (right-handed, Y up), optionally followed by the robot's base
//! pose `x y z yaw` (floor point under the base; yaw about +Y). Writes `NNNNN.png` (RGB) and
//! `NNNNN.depth` (little-endian f32 linear depth in metres, row-major) per pose.
//!
//! With `--robot`, the robot asset is spawned with RNE's asset loader, its link visuals (URDF
//! meshes) are rendered in the splat scene at each base pose, and a mast carrying a Livox
//! Mid-360 is added up to `--sensor-height` (default 0.5 m, the simulator's).

use png::{BitDepth, ColorType, Encoder};
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{
    validate_gaussian_splat_manifest_with_override, Camera, HybridRenderScene, MeshRenderCache,
    PbrMaterial, RenderScene, RenderSceneItem, VisualShape,
};
use rne_render_3dgs::{load_gaussian_splat_background, render_hybrid_scene_camera};
use rne_render_wgpu::WgpuRenderBackend;
use std::fs::{self, File};
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};

fn look_at(eye: Vec3, target: Vec3) -> Transform3 {
    let dir = (target - eye).normalize();
    let yaw = (-dir.x).atan2(-dir.z);
    let pitch = dir.y.asin();
    Transform3::from_translation_rotation(
        eye,
        Quat::from_rotation_y(yaw) * Quat::from_rotation_x(pitch),
    )
}

type Error = Box<dyn std::error::Error>;

/// The robot's render items in its base frame (x forward, y up, -z left), meshes resolved.
fn robot_items(
    asset_path: &Path,
    yaw_offset: f64,
    sensor_height: f64,
) -> Result<Vec<RenderSceneItem>, Error> {
    let asset =
        rne_assets::load_robot_asset(asset_path).map_err(|e| format!("robot asset: {e:?}"))?;
    let mut world = rne_ecs::World::new();
    let (spawned, _) = rne_assets::spawn_robot_asset(&mut world, asset_path, &asset, None)
        .map_err(|e| format!("spawn robot: {e:?}"))?;
    let mut scene = rne_ai::build_visual_render_scene(&world);
    let base = rne_world::world_transform_of(&world, spawned.base_link);
    // The base frame: the floor point under base_link, yawed by the offset.
    let frame = Transform3::from_translation_rotation(
        Vec3::new(base.translation.x, 0.0, base.translation.z),
        Quat::from_rotation_y(-yaw_offset),
    );
    let to_base = frame.inverse();
    for item in &mut scene.items {
        item.transform = to_base.mul_transform(&item.transform);
    }
    let packages = asset_path.parent().ok_or("robot asset has no directory")?;
    let roots: Vec<PathBuf> = fs::read_dir(packages)?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.is_dir())
        .collect();
    let mut cache = MeshRenderCache::new();
    for item in &mut scene.items {
        // Each mesh resolves against its own package directory (package://NAME/...).
        if let VisualShape::Mesh { path, .. } = &item.shape {
            let package = path
                .strip_prefix("package://")
                .and_then(|p| p.split('/').next());
            let root: Vec<&Path> = roots
                .iter()
                .filter(|r| package.is_some_and(|n| r.file_name().is_some_and(|f| f == n)))
                .map(PathBuf::as_path)
                .collect();
            let mut one = RenderScene {
                items: vec![item.clone()],
            };
            cache
                .resolve_scene(&mut one, &root)
                .map_err(|e| format!("mesh {path}: {e:?}"))?;
            *item = one.items.remove(0);
        }
    }
    let top = scene
        .items
        .iter()
        .filter_map(|i| i.mesh.as_ref().map(|m| (i, m)))
        .flat_map(|(i, m)| {
            m.positions.iter().map(move |p| {
                i.transform
                    .transform_point(Vec3::new(p[0] as f64, p[1] as f64, p[2] as f64))
                    .y
            })
        })
        .fold(0.12_f64, f64::max);
    let mut items = scene.items;
    for item in &mut items {
        tint(item);
    }
    // A mast up to the LiDAR and the Mid-360 (65 x 65 x 60 mm): body, scan window, top cap.
    let up = Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2); // local Z -> Y
    let metal = PbrMaterial::new([0.78, 0.80, 0.83, 1.0], 0.35, 0.3, [0.0; 3]);
    let body = PbrMaterial::new([0.16, 0.17, 0.19, 1.0], 0.45, 0.2, [0.0; 3]);
    let glass = PbrMaterial::new([0.03, 0.03, 0.035, 1.0], 0.08, 0.0, [0.0; 3]);
    let accent = PbrMaterial::new([0.96, 0.45, 0.19, 1.0], 0.4, 0.0, [0.35, 0.12, 0.03]);
    let lidar_bottom = sensor_height - 0.03;
    let mut part = |shape: VisualShape, centre: Vec3, rotation: Quat, material: PbrMaterial| {
        // RNE keeps a primitive's size in the item's transform scale.
        let at = rne_world::Transform3 {
            translation: centre,
            rotation,
            scale: Vec3::ONE,
        };
        items.push(RenderScene::item_from_visual_with_material(
            at,
            shape,
            material.base_color_rgba,
            rne_world::Transform3::IDENTITY,
            material,
        ));
    };
    let mast = (lidar_bottom - top).max(0.02);
    part(
        VisualShape::Cylinder {
            radius_m: 0.014,
            length_m: mast,
        },
        Vec3::new(0.0, top + mast / 2.0, 0.0),
        up,
        metal.clone(),
    );
    part(
        VisualShape::Box {
            size_m: Vec3::new(0.065, 0.032, 0.065),
        },
        Vec3::new(0.0, lidar_bottom + 0.016, 0.0),
        Quat::IDENTITY,
        body.clone(),
    );
    part(
        VisualShape::Box {
            size_m: Vec3::new(0.067, 0.004, 0.067),
        },
        Vec3::new(0.0, lidar_bottom + 0.004, 0.0),
        Quat::IDENTITY,
        accent,
    );
    part(
        VisualShape::Cylinder {
            radius_m: 0.031,
            length_m: 0.022,
        },
        Vec3::new(0.0, lidar_bottom + 0.043, 0.0),
        up,
        glass,
    );
    part(
        VisualShape::Cylinder {
            radius_m: 0.031,
            length_m: 0.006,
        },
        Vec3::new(0.0, lidar_bottom + 0.057, 0.0),
        up,
        body,
    );
    Ok(items)
}

/// Colours for an uncoloured CAD robot: printed plates in white PLA, servos, batteries and
/// rubber in near-black, standoffs in brass, aluminium mounts.
fn tint(item: &mut RenderSceneItem) {
    let name = match &item.shape {
        VisualShape::Mesh { path, .. } => path.to_lowercase(),
        VisualShape::Cylinder { .. } => "wheel".to_string(),
        _ => return,
    };
    let [r, g, b, _] = item.color_rgba;
    if (r - g).abs() > 0.08 || (g - b).abs() > 0.08 {
        return; // the asset has its own colour, not a neutral default
    }
    let (color, roughness, metallic) = if name.contains("servo") || name.contains("motor-") {
        ([0.06, 0.06, 0.07], 0.5, 0.0)
    } else if name.contains("battery") {
        ([0.10, 0.16, 0.30], 0.45, 0.0)
    } else if name.contains("standoff") {
        ([0.80, 0.62, 0.30], 0.3, 0.8)
    } else if name.contains("wheel") {
        ([0.10, 0.10, 0.11], 0.8, 0.0)
    } else if name.contains("mount") {
        ([0.62, 0.64, 0.68], 0.35, 0.5)
    } else if name.contains("top") || name.contains("bottom") {
        ([0.93, 0.42, 0.13], 0.55, 0.0)
    } else {
        ([0.92, 0.92, 0.90], 0.6, 0.0)
    };
    let rgba = [color[0], color[1], color[2], 1.0];
    item.color_rgba = rgba;
    item.material.base_color_rgba = rgba;
    item.material.roughness = roughness;
    item.material.metallic = metallic;
}

fn flag(args: &mut Vec<String>, name: &str) -> Option<String> {
    let i = args.iter().position(|a| a == name)?;
    let value = args.get(i + 1).cloned();
    args.drain(i..(i + 2).min(args.len()));
    value
}

fn main() -> Result<(), Error> {
    let mut args: Vec<String> = std::env::args().collect();
    let robot_path = flag(&mut args, "--robot");
    let yaw_offset: f64 = flag(&mut args, "--robot-yaw-offset").map_or(Ok(0.0), |a| a.parse())?;
    let sensor_height: f64 = flag(&mut args, "--sensor-height").map_or(Ok(0.5), |a| a.parse())?;
    if args.len() < 4 {
        return Err(
            "usage: rne_splat_render MANIFEST POSES OUT_DIR [WIDTH HEIGHT FOV_Y_DEG]".into(),
        );
    }
    let manifest = PathBuf::from(&args[1]);
    let out = PathBuf::from(&args[3]);
    let width: u32 = args.get(4).map_or(Ok(800), |a| a.parse())?;
    let height: u32 = args.get(5).map_or(Ok(450), |a| a.parse())?;
    let fov_deg: f64 = args.get(6).map_or(Ok(60.0), |a| a.parse())?;
    fs::create_dir_all(&out)?;

    let mut backend = WgpuRenderBackend::new().map_err(|e| format!("wgpu unavailable: {e}"))?;
    let env = validate_gaussian_splat_manifest_with_override(&manifest, None)
        .map_err(|e| format!("splat manifest: {e}"))?;
    let mut background = load_gaussian_splat_background(backend.device(), &env)
        .map_err(|e| format!("splat background: {e}"))?;
    let robot = robot_path
        .map(|p| robot_items(Path::new(&p), yaw_offset, sensor_height))
        .transpose()?;
    let camera = Camera::new(width, height, fov_deg.to_radians());

    let poses = BufReader::new(File::open(&args[2])?);
    for (i, line) in poses.lines().enumerate() {
        let line = line?;
        let v: Vec<f64> = line
            .split_whitespace()
            .map(str::parse)
            .collect::<Result<_, _>>()?;
        if v.len() != 6 && v.len() != 10 {
            return Err(format!("pose line {}: expected 6 or 10 numbers", i + 1).into());
        }
        let mut foreground = RenderScene::new();
        if let (Some(items), true) = (&robot, v.len() == 10) {
            let base = Transform3::from_translation_rotation(
                Vec3::new(v[6], v[7], v[8]),
                Quat::from_rotation_y(v[9]),
            );
            foreground.items = items
                .iter()
                .map(|item| RenderSceneItem {
                    transform: base.mul_transform(&item.transform),
                    ..item.clone()
                })
                .collect();
        }
        let hybrid = HybridRenderScene::new(env.clone(), foreground);
        let view = look_at(Vec3::new(v[0], v[1], v[2]), Vec3::new(v[3], v[4], v[5]));
        let pass = render_hybrid_scene_camera(
            &mut backend,
            &mut background,
            &camera,
            &view,
            &hybrid,
            [0.93, 0.94, 0.95, 1.0],
        )
        .map_err(|e| format!("render: {e}"))?;
        let mut encoder = Encoder::new(
            BufWriter::new(File::create(out.join(format!("{i:05}.png")))?),
            width,
            height,
        );
        encoder.set_color(ColorType::Rgba);
        encoder.set_depth(BitDepth::Eight);
        encoder
            .write_header()?
            .write_image_data(&pass.color.rgba8)?;
        let mut depth = BufWriter::new(File::create(out.join(format!("{i:05}.depth")))?);
        for d in &pass.depth.depth_m {
            depth.write_all(&d.to_le_bytes())?;
        }
    }
    Ok(())
}
