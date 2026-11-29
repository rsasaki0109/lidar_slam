//! Renders a Gaussian-splat environment from a list of camera poses (for run videos).
//!
//! ```text
//! rne_splat_render MANIFEST POSES OUT_DIR [WIDTH HEIGHT FOV_Y_DEG]
//! ```
//!
//! POSES: one camera per line, `eye_x eye_y eye_z target_x target_y target_z` in the
//! environment's RNE world frame (right-handed, Y up). Writes `NNNNN.png` (RGB) and
//! `NNNNN.depth` (little-endian f32 linear depth in metres, row-major) per pose.

use png::{BitDepth, ColorType, Encoder};
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{validate_gaussian_splat_manifest_with_override, Camera, HybridRenderScene, RenderScene};
use rne_render_3dgs::{load_gaussian_splat_background, render_hybrid_scene_camera};
use rne_render_wgpu::WgpuRenderBackend;
use std::fs::{self, File};
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::PathBuf;

fn look_at(eye: Vec3, target: Vec3) -> Transform3 {
    let dir = (target - eye).normalize();
    let yaw = (-dir.x).atan2(-dir.z);
    let pitch = dir.y.asin();
    Transform3::from_translation_rotation(eye, Quat::from_rotation_y(yaw) * Quat::from_rotation_x(pitch))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        return Err("usage: rne_splat_render MANIFEST POSES OUT_DIR [WIDTH HEIGHT FOV_Y_DEG]".into());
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
    let hybrid = HybridRenderScene::new(env.clone(), RenderScene::new());
    let camera = Camera::new(width, height, fov_deg.to_radians());

    let poses = BufReader::new(File::open(&args[2])?);
    for (i, line) in poses.lines().enumerate() {
        let line = line?;
        let v: Vec<f64> = line.split_whitespace().map(str::parse).collect::<Result<_, _>>()?;
        if v.len() != 6 {
            return Err(format!("pose line {}: expected 6 numbers", i + 1).into());
        }
        let view = look_at(Vec3::new(v[0], v[1], v[2]), Vec3::new(v[3], v[4], v[5]));
        let pass = render_hybrid_scene_camera(
            &mut backend, &mut background, &camera, &view, &hybrid, [0.93, 0.94, 0.95, 1.0])
            .map_err(|e| format!("render: {e}"))?;
        let mut encoder = Encoder::new(
            BufWriter::new(File::create(out.join(format!("{i:05}.png")))?), width, height);
        encoder.set_color(ColorType::Rgba);
        encoder.set_depth(BitDepth::Eight);
        encoder.write_header()?.write_image_data(&pass.color.rgba8)?;
        let mut depth = BufWriter::new(File::create(out.join(format!("{i:05}.depth")))?);
        for d in &pass.depth.depth_m {
            depth.write_all(&d.to_le_bytes())?;
        }
    }
    Ok(())
}
