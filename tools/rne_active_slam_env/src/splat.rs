//! LiDAR returns from a 3D Gaussian Splatting scene.
//!
//! Each Gaussian keeps its mean, full covariance (scale and rotation of the PLY, then the
//! manifest's pose) and opacity. A ray walks a uniform grid of the Gaussians' 3-sigma boxes;
//! every Gaussian it meets contributes, at the ray's point of closest approach in the Gaussian's
//! own metric, alpha = opacity * exp(-0.5 * m^2), m the Mahalanobis distance of the ray there,
//! as 3DGS composites colour. Transmittance falls front to back; the return is the first
//! Gaussian that takes it below `HIT_TRANSMITTANCE`.
//!
//! Frames: the splat scene is RNE's y-up world, the frame the LiDAR model casts its rays in.

use std::fs::File;
use std::io::{BufRead, BufReader, Read};
use std::path::Path;

use rne_ecs::Entity;
use rne_math::{Quat, Vec3};
use rne_physics::{PhysicsError, PhysicsWorldId, RaycastHit, RaycastQuery};
use rne_sensor::LidarRaycaster;
use serde::Deserialize;

const CELL_M: f64 = 0.25;
const HIT_TRANSMITTANCE: f64 = 0.5;
const MIN_ALPHA: f64 = 0.004;

/// The splat scene of a world file: an RNE splat manifest's PLY and pose.
#[derive(Clone, Debug, Deserialize)]
pub struct SplatSpec {
    /// PLY path (absolute, or relative to the working directory).
    pub ply: String,
    #[serde(default = "identity_xyzw")]
    pub rotation_xyzw: [f64; 4],
    #[serde(default)]
    pub translation_m: [f64; 3],
    #[serde(default = "one")]
    pub scale: f64,
    /// Gaussians below this opacity are ignored.
    #[serde(default = "default_min_opacity")]
    pub min_opacity: f64,
    /// Gaussians with a 1-sigma axis longer than this [m] are ignored (sky and floaters).
    #[serde(default = "default_max_sigma")]
    pub max_sigma_m: f64,
}

fn identity_xyzw() -> [f64; 4] {
    [0.0, 0.0, 0.0, 1.0]
}
fn one() -> f64 {
    1.0
}
fn default_min_opacity() -> f64 {
    0.05
}
fn default_max_sigma() -> f64 {
    0.6
}

struct Gaussian {
    mean: [f64; 3],
    inv_cov: [f64; 6], // xx xy xz yy yz zz
    opacity: f64,
}

/// Gaussians binned in a uniform grid, as a [`LidarRaycaster`].
pub struct SplatWorld {
    gaussians: Vec<Gaussian>,
    origin: [f64; 3],
    dims: [usize; 3],
    cell_start: Vec<u32>,
    cell_items: Vec<u32>,
    entity: Entity,
}

fn quat_matrix(q: Quat) -> [[f64; 3]; 3] {
    let c = |v: Vec3| q * v;
    let (x, y, z) = (c(Vec3::X), c(Vec3::Y), c(Vec3::Z));
    [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]]
}

fn read_ply(path: &Path) -> Result<(Vec<String>, Vec<f32>), String> {
    let mut reader =
        BufReader::new(File::open(path).map_err(|e| format!("{}: {e}", path.display()))?);
    let mut props = Vec::new();
    let mut count = 0usize;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).map_err(|e| e.to_string())? == 0 {
            return Err("PLY header without end_header".into());
        }
        let line = line.trim();
        if let Some(rest) = line.strip_prefix("element vertex ") {
            count = rest.parse().map_err(|_| "bad vertex count".to_string())?;
        } else if let Some(rest) = line.strip_prefix("property float ") {
            props.push(rest.to_string());
        } else if line.starts_with("property") {
            return Err(format!("unsupported PLY property: {line}"));
        } else if line == "end_header" {
            break;
        }
    }
    let mut bytes = vec![0u8; count * props.len() * 4];
    reader.read_exact(&mut bytes).map_err(|e| e.to_string())?;
    let values = bytes
        .chunks_exact(4)
        .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .collect();
    Ok((props, values))
}

impl SplatWorld {
    /// Loads and bins the Gaussians of `spec`.
    pub fn load(spec: &SplatSpec, entity: Entity) -> Result<Self, String> {
        let (props, values) = read_ply(Path::new(&spec.ply))?;
        let col = |name: &str| {
            props
                .iter()
                .position(|p| p == name)
                .ok_or_else(|| format!("PLY has no {name}"))
        };
        let (cx, cy, cz, co) = (col("x")?, col("y")?, col("z")?, col("opacity")?);
        let cs = [col("scale_0")?, col("scale_1")?, col("scale_2")?];
        let cr = [col("rot_0")?, col("rot_1")?, col("rot_2")?, col("rot_3")?];
        let [qx, qy, qz, qw] = spec.rotation_xyzw;
        let manifest = quat_matrix(Quat::from_xyzw(qx, qy, qz, qw).normalize());
        let n = props.len();
        let mut gaussians = Vec::new();
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut extents = Vec::new();
        for row in values.chunks_exact(n) {
            let opacity = 1.0 / (1.0 + (-(row[co] as f64)).exp());
            if opacity < spec.min_opacity {
                continue;
            }
            let s = cs.map(|c| (row[c] as f64).exp() * spec.scale);
            if s.iter().any(|v| *v > spec.max_sigma_m) {
                continue;
            }
            // 3DGS stores the rotation as w, x, y, z.
            let local = Quat::from_xyzw(
                row[cr[1]] as f64,
                row[cr[2]] as f64,
                row[cr[3]] as f64,
                row[cr[0]] as f64,
            );
            if local.length() < 1e-12 {
                continue;
            }
            let r = mul3(&manifest, &quat_matrix(local.normalize()));
            // inverse covariance = R diag(1/s^2) R^T; covariance diagonal for the 3-sigma box.
            let mut inv = [0.0; 6];
            let mut diag = [0.0; 3];
            let idx = [(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)];
            for (k, (i, j)) in idx.iter().enumerate() {
                inv[k] = (0..3).map(|a| r[*i][a] * r[*j][a] / (s[a] * s[a])).sum();
            }
            for (i, d) in diag.iter_mut().enumerate() {
                *d = (0..3)
                    .map(|a| r[i][a] * r[i][a] * s[a] * s[a])
                    .sum::<f64>()
                    .sqrt();
            }
            let p = [row[cx] as f64, row[cy] as f64, row[cz] as f64];
            let mut mean = [0.0; 3];
            for (i, m) in mean.iter_mut().enumerate() {
                *m = (0..3).map(|a| manifest[i][a] * p[a]).sum::<f64>() * spec.scale
                    + spec.translation_m[i];
            }
            for i in 0..3 {
                lo[i] = lo[i].min(mean[i] - 3.0 * diag[i]);
                hi[i] = hi[i].max(mean[i] + 3.0 * diag[i]);
            }
            extents.push(diag);
            gaussians.push(Gaussian {
                mean,
                inv_cov: inv,
                opacity,
            });
        }
        if gaussians.is_empty() {
            return Err("no Gaussian passed the opacity and size filters".into());
        }
        let dims = [0, 1, 2].map(|i| (((hi[i] - lo[i]) / CELL_M).ceil() as usize).max(1));
        let cell_of =
            |v: f64, i: usize| (((v - lo[i]) / CELL_M).floor().max(0.0) as usize).min(dims[i] - 1);
        let mut counts = vec![0u32; dims[0] * dims[1] * dims[2] + 1];
        let mut ranges = Vec::with_capacity(gaussians.len());
        for (g, e) in gaussians.iter().zip(&extents) {
            let a = [0, 1, 2].map(|i| cell_of(g.mean[i] - 3.0 * e[i], i));
            let b = [0, 1, 2].map(|i| cell_of(g.mean[i] + 3.0 * e[i], i));
            for x in a[0]..=b[0] {
                for y in a[1]..=b[1] {
                    for z in a[2]..=b[2] {
                        counts[(x * dims[1] + y) * dims[2] + z + 1] += 1;
                    }
                }
            }
            ranges.push((a, b));
        }
        for i in 1..counts.len() {
            counts[i] += counts[i - 1];
        }
        let mut fill = counts.clone();
        let mut items = vec![0u32; *counts.last().unwrap() as usize];
        for (gi, (a, b)) in ranges.iter().enumerate() {
            for x in a[0]..=b[0] {
                for y in a[1]..=b[1] {
                    for z in a[2]..=b[2] {
                        let c = (x * dims[1] + y) * dims[2] + z;
                        items[fill[c] as usize] = gi as u32;
                        fill[c] += 1;
                    }
                }
            }
        }
        Ok(Self {
            gaussians,
            origin: lo,
            dims,
            cell_start: counts,
            cell_items: items,
            entity,
        })
    }

    /// Number of Gaussians kept.
    pub fn len(&self) -> usize {
        self.gaussians.len()
    }

    /// The distance at which a ray's transmittance falls below `HIT_TRANSMITTANCE`.
    fn cast(&self, o: [f64; 3], d: [f64; 3], max_t: f64) -> Option<f64> {
        // Clip the ray to the grid, then 3D DDA.
        let hi = [0, 1, 2].map(|i| self.origin[i] + self.dims[i] as f64 * CELL_M);
        let (mut t0, mut t1) = (0.0_f64, max_t);
        for i in 0..3 {
            if d[i].abs() < 1e-12 {
                if o[i] < self.origin[i] || o[i] > hi[i] {
                    return None;
                }
            } else {
                let (mut a, mut b) = ((self.origin[i] - o[i]) / d[i], (hi[i] - o[i]) / d[i]);
                if a > b {
                    std::mem::swap(&mut a, &mut b);
                }
                t0 = t0.max(a);
                t1 = t1.min(b);
            }
        }
        if t0 >= t1 {
            return None;
        }
        let p = [0, 1, 2].map(|i| o[i] + d[i] * (t0 + 1e-9));
        let mut cell = [0, 1, 2].map(|i| {
            (((p[i] - self.origin[i]) / CELL_M).floor().max(0.0) as usize).min(self.dims[i] - 1)
        });
        let step = [0, 1, 2].map(|i| if d[i] > 0.0 { 1i64 } else { -1i64 });
        let delta = [0, 1, 2].map(|i| {
            if d[i].abs() < 1e-12 {
                f64::INFINITY
            } else {
                CELL_M / d[i].abs()
            }
        });
        let mut next = [0, 1, 2].map(|i| {
            if d[i].abs() < 1e-12 {
                f64::INFINITY
            } else {
                let edge =
                    self.origin[i] + (cell[i] as f64 + if d[i] > 0.0 { 1.0 } else { 0.0 }) * CELL_M;
                (edge - o[i]) / d[i]
            }
        });
        let mut transmittance = 1.0;
        let mut t_enter = t0;
        let mut found: Vec<(f64, f64)> = Vec::new();
        loop {
            let axis = if next[0] < next[1] {
                if next[0] < next[2] {
                    0
                } else {
                    2
                }
            } else if next[1] < next[2] {
                1
            } else {
                2
            };
            let t_exit = next[axis].min(t1);
            let c = (cell[0] * self.dims[1] + cell[1]) * self.dims[2] + cell[2];
            found.clear();
            for &gi in
                &self.cell_items[self.cell_start[c] as usize..self.cell_start[c + 1] as usize]
            {
                let g = &self.gaussians[gi as usize];
                let m = [g.mean[0] - o[0], g.mean[1] - o[1], g.mean[2] - o[2]];
                let q = &g.inv_cov;
                let qd = [
                    q[0] * d[0] + q[1] * d[1] + q[2] * d[2],
                    q[1] * d[0] + q[3] * d[1] + q[4] * d[2],
                    q[2] * d[0] + q[4] * d[1] + q[5] * d[2],
                ];
                let a = d[0] * qd[0] + d[1] * qd[1] + d[2] * qd[2];
                let b = m[0] * qd[0] + m[1] * qd[1] + m[2] * qd[2];
                let t = b / a;
                // Each Gaussian is counted once: in the cell holding its closest approach.
                if t < t_enter || t >= t_exit || t <= 0.05 {
                    continue;
                }
                let qm = [
                    q[0] * m[0] + q[1] * m[1] + q[2] * m[2],
                    q[1] * m[0] + q[3] * m[1] + q[4] * m[2],
                    q[2] * m[0] + q[4] * m[1] + q[5] * m[2],
                ];
                let m2 = (m[0] * qm[0] + m[1] * qm[1] + m[2] * qm[2] - b * b / a).max(0.0);
                let alpha = (g.opacity * (-0.5 * m2).exp()).min(0.99);
                if alpha >= MIN_ALPHA {
                    found.push((t, alpha));
                }
            }
            found.sort_by(|a, b| a.0.total_cmp(&b.0));
            for &(t, alpha) in &found {
                transmittance *= 1.0 - alpha;
                if transmittance < HIT_TRANSMITTANCE {
                    return Some(t);
                }
            }
            if next[axis] >= t1 {
                return None;
            }
            t_enter = next[axis];
            let moved = cell[axis] as i64 + step[axis];
            if moved < 0 || moved >= self.dims[axis] as i64 {
                return None;
            }
            cell[axis] = moved as usize;
            next[axis] += delta[axis];
        }
    }
}

fn mul3(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    out
}

impl LidarRaycaster for SplatWorld {
    fn lidar_raycast(
        &self,
        _: PhysicsWorldId,
        query: RaycastQuery,
    ) -> Result<Vec<RaycastHit>, PhysicsError> {
        let o = [query.origin_m.x, query.origin_m.y, query.origin_m.z];
        let d = [query.direction.x, query.direction.y, query.direction.z];
        Ok(self
            .cast(o, d, query.max_distance_m)
            .map(|t| RaycastHit {
                entity: self.entity,
                point_m: query.origin_m + query.direction * t,
                normal: -query.direction,
                distance_m: t,
            })
            .into_iter()
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    /// Writes a 3DGS PLY of isotropic Gaussians (x y z, sigma [m], opacity) and loads it.
    fn world(gaussians: &[([f32; 3], f32, f32)]) -> SplatWorld {
        static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!("splat_test_{}_{n}.ply", std::process::id()));
        let mut f = File::create(&path).unwrap();
        let props = [
            "x", "y", "z", "opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2",
            "rot_3",
        ];
        write!(
            f,
            "ply\nformat binary_little_endian 1.0\nelement vertex {}\n",
            gaussians.len()
        )
        .unwrap();
        for p in props {
            writeln!(f, "property float {p}").unwrap();
        }
        writeln!(f, "end_header").unwrap();
        for (mean, sigma, opacity) in gaussians {
            let logit = (opacity / (1.0 - opacity)).ln();
            let s = sigma.ln();
            for v in [
                mean[0], mean[1], mean[2], logit, s, s, s, 1.0, 0.0, 0.0, 0.0,
            ] {
                f.write_all(&v.to_le_bytes()).unwrap();
            }
        }
        drop(f);
        let spec = SplatSpec {
            ply: path.to_string_lossy().into_owned(),
            rotation_xyzw: identity_xyzw(),
            translation_m: [0.0; 3],
            scale: 1.0,
            min_opacity: default_min_opacity(),
            max_sigma_m: default_max_sigma(),
        };
        let loaded = SplatWorld::load(&spec, Entity::from_raw(0)).unwrap();
        std::fs::remove_file(path).unwrap();
        loaded
    }

    #[test]
    fn ray_stops_in_front_of_the_first_opaque_gaussian() {
        let w = world(&[([2.0, 0.0, 0.0], 0.05, 0.95), ([4.0, 0.0, 0.0], 0.05, 0.95)]);
        let t = w.cast([0.0; 3], [1.0, 0.0, 0.0], 10.0).unwrap();
        assert!((t - 2.0).abs() < 0.01, "{t}");
        // A ray passing 3 sigma beside both misses.
        assert!(w.cast([0.0, 0.15, 0.0], [1.0, 0.0, 0.0], 10.0).is_none());
        // Out of range.
        assert!(w.cast([0.0; 3], [1.0, 0.0, 0.0], 1.5).is_none());
    }

    #[test]
    fn faint_gaussians_accumulate_until_the_ray_is_blocked() {
        // Each takes 30 %: transmittance 0.7, 0.49 -> the second stops the ray.
        let w = world(&[([1.0, 0.0, 0.0], 0.05, 0.3), ([1.5, 0.0, 0.0], 0.05, 0.3)]);
        let t = w.cast([0.0; 3], [1.0, 0.0, 0.0], 10.0).unwrap();
        assert!((t - 1.5).abs() < 0.01, "{t}");
    }
}
