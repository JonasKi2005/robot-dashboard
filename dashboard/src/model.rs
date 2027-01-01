//! Robot model read from a URDF file: meshes, joints and forward kinematics.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use glam::{DMat3, DQuat, DVec3, EulerRot, Mat4, Quat, Vec3};
use joint_lib::dynamics::{Body, Dynamics, JointKind};
use urdf_rs::{Geometry, JointType};

/// Edges sharper than this stay visible, flatter ones are smoothed.
const CREASE_COS: f32 = 0.82; // 35°

pub struct Visual {
    pub link: usize,
    /// Three corners per triangle: position and normal, in the link frame.
    pub vertices: Vec<[f32; 6]>,
    pub color: [f32; 3],
}

struct Joint {
    parent: usize,
    child: usize,
    origin: Mat4,
    axis: Vec3,
    slides: bool,
    /// Index into the angles, `None` for a fixed joint.
    index: Option<usize>,
}

pub struct RobotModel {
    pub name: String,
    pub visuals: Vec<Visual>,
    /// Moving joints from the base to the tool: name and driven link.
    pub moving: Vec<(String, usize)>,
    /// Parts that could not be loaded.
    pub warnings: Vec<String>,
    /// Torque calculation, `None` if the URDF has no masses.
    pub dynamics: Option<Dynamics>,
    joints: Vec<Joint>,
    link_count: usize,
    last_link: usize,
}

impl RobotModel {
    pub fn load(path: &Path) -> Result<Self, String> {
        let robot =
            urdf_rs::read_file(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let folder = path.parent().unwrap_or(Path::new("."));
        let links: HashMap<&str, usize> =
            robot.links.iter().enumerate().map(|(i, l)| (l.name.as_str(), i)).collect();
        let palette: HashMap<&str, [f32; 3]> = robot
            .materials
            .iter()
            .filter_map(|m| Some((m.name.as_str(), rgb(m.color.as_ref()?))))
            .collect();

        let mut model = Self {
            name: robot.name.clone(),
            visuals: Vec::new(),
            moving: Vec::new(),
            warnings: Vec::new(),
            dynamics: None,
            joints: Vec::new(),
            link_count: robot.links.len(),
            last_link: 0,
        };

        for (link, data) in robot.links.iter().enumerate() {
            for visual in &data.visual {
                let triangles = match triangles(&visual.geometry, folder) {
                    Ok(triangles) => triangles,
                    Err(e) => {
                        model.warnings.push(format!("{}: {e}", data.name));
                        continue;
                    }
                };
                let origin = pose(&visual.origin);
                let moved: Vec<[Vec3; 3]> =
                    triangles.iter().map(|t| t.map(|p| origin.transform_point3(p))).collect();
                let color = visual
                    .material
                    .as_ref()
                    .and_then(|m| {
                        let own = m.color.as_ref().map(rgb);
                        own.or_else(|| palette.get(m.name.as_str()).copied())
                    })
                    .unwrap_or([0.75, 0.77, 0.80]);
                model.visuals.push(Visual { link, vertices: smooth(&moved), color });
            }
        }

        // Walk the tree from the base, so that parents always come first.
        let index_of = |name: &str| {
            links.get(name).copied().ok_or_else(|| format!("joint refers to unknown link {name}"))
        };
        let mut open = Vec::new();
        for joint in &robot.joints {
            open.push((index_of(&joint.parent.link)?, index_of(&joint.child.link)?, joint));
        }
        let mut reached: Vec<usize> =
            (0..robot.links.len()).filter(|l| open.iter().all(|(_, child, _)| child != l)).collect();
        let mut bodies: Vec<Body> = Vec::new();
        // Where the body of a link is in that list
        let mut body_of: HashMap<usize, usize> = HashMap::new();
        for &link in &reached {
            body_of.insert(link, bodies.len());
            bodies.push(body(&robot.links[link], None, None, JointKind::Fixed));
        }
        let mut next = 0;
        while let Some(&link) = reached.get(next) {
            next += 1;
            for (_, child, joint) in open.extract_if(.., |(parent, _, _)| *parent == link) {
                let moves = !matches!(joint.joint_type, JointType::Fixed | JointType::Floating);
                let index = moves.then_some(model.moving.len());
                if moves {
                    model.moving.push((joint.name.clone(), child));
                }
                let axis = dvec3(&joint.axis.xyz.0).normalize_or(DVec3::X);
                let kind = match (index, &joint.joint_type) {
                    (None, _) => JointKind::Fixed,
                    (Some(index), JointType::Prismatic) => JointKind::Slides { index, axis },
                    (Some(index), _) => JointKind::Turns { index, axis },
                };
                body_of.insert(child, bodies.len());
                let parent = Some(body_of[&link]);
                bodies.push(body(&robot.links[child], parent, Some(&joint.origin), kind));
                model.joints.push(Joint {
                    parent: link,
                    child,
                    origin: pose(&joint.origin),
                    axis: vec3(&joint.axis.xyz.0).normalize_or(Vec3::X),
                    slides: matches!(joint.joint_type, JointType::Prismatic),
                    index,
                });
                model.last_link = child;
                reached.push(child);
            }
        }
        if !open.is_empty() {
            return Err("the joints of the URDF form a loop".into());
        }
        if model.visuals.is_empty() {
            return Err(format!("nothing to show in this URDF. {}", model.warnings.join("; ")));
        }
        model.dynamics = Dynamics::new(bodies, body_of[&model.last_link]);
        Ok(model)
    }

    /// Pose of every link for the given joint angles in radians.
    pub fn link_poses(&self, angles: &[f32]) -> Vec<Mat4> {
        let mut poses = vec![Mat4::IDENTITY; self.link_count];
        for joint in &self.joints {
            let value = joint.index.and_then(|i| angles.get(i)).copied().unwrap_or(0.0);
            let motion = if joint.slides {
                Mat4::from_translation(joint.axis * value)
            } else {
                Mat4::from_axis_angle(joint.axis, value)
            };
            poses[joint.child] = poses[joint.parent] * joint.origin * motion;
        }
        poses
    }

    /// Origin of the last link in metres.
    pub fn tool_position(&self, poses: &[Mat4]) -> Vec3 {
        poses[self.last_link].w_axis.truncate()
    }

    /// Lowest and highest corner of the model in the given pose.
    pub fn bounds(&self, poses: &[Mat4]) -> (Vec3, Vec3) {
        let mut low = Vec3::splat(f32::MAX);
        let mut high = Vec3::splat(f32::MIN);
        for visual in &self.visuals {
            for v in &visual.vertices {
                let p = poses[visual.link].transform_point3(Vec3::new(v[0], v[1], v[2]));
                low = low.min(p);
                high = high.max(p);
            }
        }
        (low, high)
    }
}

/// Mass, centre of mass and inertia of a link and the joint that holds it.
fn body(
    link: &urdf_rs::Link,
    parent: Option<usize>,
    origin: Option<&urdf_rs::Pose>,
    joint: JointKind,
) -> Body {
    let i = &link.inertial.inertia;
    let inertia = DMat3::from_cols_array(&[
        i.ixx, i.ixy, i.ixz, //
        i.ixy, i.iyy, i.iyz, //
        i.ixz, i.iyz, i.izz,
    ]);
    let turned = rotation(&link.inertial.origin);
    Body {
        parent,
        position: origin.map_or(DVec3::ZERO, |o| dvec3(&o.xyz.0)),
        rotation: origin.map_or(DMat3::IDENTITY, rotation),
        joint,
        mass: link.inertial.mass.value,
        center: dvec3(&link.inertial.origin.xyz.0),
        inertia: turned * inertia * turned.transpose(),
    }
}

fn rotation(pose: &urdf_rs::Pose) -> DMat3 {
    let [roll, pitch, yaw] = pose.rpy.0;
    DMat3::from_quat(DQuat::from_euler(EulerRot::ZYX, yaw, pitch, roll))
}

fn dvec3(v: &[f64; 3]) -> DVec3 {
    DVec3::from_array(*v)
}

fn rgb(color: &urdf_rs::Color) -> [f32; 3] {
    let c = &color.rgba.0;
    [c[0] as f32, c[1] as f32, c[2] as f32]
}

fn vec3(v: &[f64; 3]) -> Vec3 {
    Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32)
}

fn pose(pose: &urdf_rs::Pose) -> Mat4 {
    let [roll, pitch, yaw] = pose.rpy.0.map(|a| a as f32);
    let rotation = Quat::from_euler(EulerRot::ZYX, yaw, pitch, roll);
    Mat4::from_rotation_translation(rotation, vec3(&pose.xyz.0))
}

fn triangles(geometry: &Geometry, folder: &Path) -> Result<Vec<[Vec3; 3]>, String> {
    Ok(match geometry {
        Geometry::Mesh { filename, scale } => {
            let path = find_mesh(filename, folder)?;
            let scale = scale.as_ref().map_or(Vec3::ONE, |s| vec3(&s.0));
            let data = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            let mut mesh = read_stl(&data).map_err(|e| format!("{}: {e}", path.display()))?;
            mesh.iter_mut().flatten().for_each(|p| *p *= scale);
            mesh
        }
        Geometry::Box { size } => {
            let half = vec3(&size.0) / 2.0;
            let mut out = Vec::new();
            for (n, u, v) in [(Vec3::X, Vec3::Y, Vec3::Z), (Vec3::Y, Vec3::Z, Vec3::X), (Vec3::Z, Vec3::X, Vec3::Y)] {
                for s in [1.0, -1.0] {
                    let corner = |a: f32, b: f32| (n * s + u * a * s + v * b) * half;
                    let q = [corner(-1.0, -1.0), corner(1.0, -1.0), corner(1.0, 1.0), corner(-1.0, 1.0)];
                    out.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
                }
            }
            out
        }
        Geometry::Cylinder { radius, length } => {
            let (r, h) = (*radius as f32, *length as f32 / 2.0);
            lathe(&[(0.0, -h), (r, -h), (r, h), (0.0, h)])
        }
        Geometry::Sphere { radius } => lathe(&arc(*radius as f32, 0.0)),
        Geometry::Capsule { radius, length } => lathe(&arc(*radius as f32, *length as f32 / 2.0)),
    })
}

/// Half circle from the south to the north pole, its halves `offset` apart.
fn arc(radius: f32, offset: f32) -> Vec<(f32, f32)> {
    (0..=20)
        .map(|i| {
            let a = (i as f32 / 20.0 - 0.5) * std::f32::consts::PI;
            (radius * a.cos(), radius * a.sin() + if i <= 10 { -offset } else { offset })
        })
        .collect()
}

/// Turns a profile of (radius, z) points around the z axis.
fn lathe(profile: &[(f32, f32)]) -> Vec<[Vec3; 3]> {
    const SIDES: usize = 40;
    let point = |(r, z): (f32, f32), side: usize| {
        let (sin, cos) = (side as f32 / SIDES as f32 * std::f32::consts::TAU).sin_cos();
        Vec3::new(r * cos, r * sin, z)
    };
    let mut out = Vec::new();
    for pair in profile.windows(2) {
        for side in 0..SIDES {
            let (a, b) = (point(pair[0], side), point(pair[0], side + 1));
            let (c, d) = (point(pair[1], side + 1), point(pair[1], side));
            out.extend([[a, b, c], [a, c, d]]);
        }
    }
    out
}

/// Resolves `package://name/path` and paths relative to the URDF.
fn find_mesh(name: &str, folder: &Path) -> Result<PathBuf, String> {
    if !name.to_lowercase().ends_with(".stl") {
        return Err(format!("{name}: only STL meshes are supported"));
    }
    let plain = name.strip_prefix("file://").unwrap_or(name);
    let Some(rest) = plain.strip_prefix("package://") else {
        return Ok(folder.join(plain));
    };
    // The package folder is the URDF folder or one of those above it.
    let inside = rest.split_once('/').map_or(rest, |(_, path)| path);
    folder
        .ancestors()
        .take(4)
        .flat_map(|dir| [dir.join(rest), dir.join(inside)])
        .find(|path| path.exists())
        .ok_or_else(|| format!("{name} not found"))
}

fn read_stl(data: &[u8]) -> Result<Vec<[Vec3; 3]>, String> {
    let count = data.get(80..84).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
    // Binary files may start with "solid" too, so the size decides.
    if let Some(count) = count
        && data.len() - 84 == count.saturating_mul(50)
    {
        let float = |b: &[u8]| f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let corner = |b: &[u8]| Vec3::new(float(b), float(&b[4..]), float(&b[8..]));
        return Ok(data[84..]
            .chunks_exact(50)
            .map(|t| [corner(&t[12..]), corner(&t[24..]), corner(&t[36..])])
            .collect());
    }
    let text = std::str::from_utf8(data).map_err(|_| "not a valid STL file")?;
    let mut points = Vec::new();
    for line in text.lines() {
        if let Some(rest) = line.trim().strip_prefix("vertex") {
            let v: Vec<f32> = rest.split_whitespace().filter_map(|n| n.parse().ok()).collect();
            let [x, y, z] = v[..] else { return Err("bad vertex in STL file".into()) };
            points.push(Vec3::new(x, y, z));
        }
    }
    if points.is_empty() {
        return Err("no triangles in STL file".into());
    }
    Ok(points.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect())
}

/// Adds normals, averaged over the faces that meet at less than the crease.
fn smooth(triangles: &[[Vec3; 3]]) -> Vec<[f32; 6]> {
    // Twice the area times the normal, so that large faces count more.
    let faces: Vec<Vec3> =
        triangles.iter().map(|[a, b, c]| (*b - *a).cross(*c - *a)).collect();
    let key = |p: Vec3| (p * 1e5).round().to_array().map(|v| v as i32);
    let mut around: HashMap<[i32; 3], Vec<u32>> = HashMap::new();
    for (i, triangle) in triangles.iter().enumerate() {
        for corner in triangle {
            around.entry(key(*corner)).or_default().push(i as u32);
        }
    }
    let mut out = Vec::with_capacity(triangles.len() * 3);
    for (triangle, face) in triangles.iter().zip(&faces) {
        let own = face.normalize_or_zero();
        if own == Vec3::ZERO {
            continue; // no area, nothing to see
        }
        for corner in triangle {
            let sum: Vec3 = around[&key(*corner)]
                .iter()
                .map(|&i| faces[i as usize])
                .filter(|f| f.normalize_or_zero().dot(own) > CREASE_COS)
                .sum();
            let n = sum.normalize_or(own);
            out.push([corner.x, corner.y, corner.z, n.x, n.y, n.z]);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use joint_lib::dynamics::{Motion, Payload};

    fn robot_arm() -> RobotModel {
        RobotModel::load(&crate::settings::project_dir().join(crate::robot_view::BUILT_IN)).unwrap()
    }

    #[test]
    fn built_in_model_is_complete() {
        let model = robot_arm();
        assert!(model.warnings.is_empty(), "{:?}", model.warnings);
        let names: Vec<&str> = model.moving.iter().map(|(name, _)| name.as_str()).collect();
        assert_eq!(names, ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]);
        // Size of the assembly in Fusion without the cables
        let (low, high) = model.bounds(&model.link_poses(&[0.0; 6]));
        assert!(low.z.abs() < 1e-3 && (high.z - 0.7353).abs() < 1e-3, "{low} {high}");
    }

    #[test]
    fn kinematics_match_the_dimensions_of_the_arm() {
        let model = robot_arm();
        let tool = |angles: [f32; 6]| {
            let poses = model.link_poses(&angles.map(f32::to_radians));
            model.tool_position(&poses)
        };
        let near = |a: Vec3, b: Vec3| assert!(a.distance(b) < 1e-4, "{a} is not {b}");
        near(tool([0.0; 6]), Vec3::new(0.041, 0.0, 0.7354));
        // Shoulder forward by 90° about +x puts the arm along -y
        near(tool([0.0, 90.0, 0.0, 0.0, 0.0, 0.0]), Vec3::new(0.041, -0.5671, 0.1683));
        near(tool([90.0, 0.0, 0.0, 0.0, 0.0, 0.0]), Vec3::new(0.0, 0.041, 0.7354));
        near(tool([0.0, 0.0, 90.0, 0.0, 0.0, 0.0]), Vec3::new(0.041, -0.3171, 0.4183));
    }

    #[test]
    fn stretched_arm_loads_the_shoulder() {
        let dynamics = robot_arm().dynamics.unwrap();
        let hold = |degrees: [f64; 6], payload| {
            dynamics.holding_torques(&degrees.map(f64::to_radians), payload)
        };
        let none = Payload::default();
        // Computed apart from this code, from the masses in Fusion
        let flat = hold([0.0, 90.0, 0.0, 0.0, 0.0, 0.0], none);
        assert!((flat[1] + 13.50).abs() < 0.02 && (flat[2] + 4.29).abs() < 0.02, "{flat:?}");
        assert!((flat[4] + 0.57).abs() < 0.01 && flat[0].abs() < 1e-9, "{flat:?}");
        // 1 kg at the flange, 567.1 mm from the shoulder
        let loaded = hold([0.0, 90.0, 0.0, 0.0, 0.0, 0.0], Payload { mass: 1.0, distance: 0.0 });
        assert!((loaded[1] - flat[1] + 9.81 * 0.5671).abs() < 1e-3, "{loaded:?}");
    }

    #[test]
    fn torque_and_speed_give_the_change_of_energy() {
        // Every joint swings; the work of the joints has to end up in the links.
        let dynamics = robot_arm().dynamics.unwrap();
        let payload = Payload { mass: 0.8, distance: 0.05 };
        let motion = |t: f64| -> Vec<Motion> {
            (0..6)
                .map(|i| {
                    let (a, w) = (0.5 + 0.1 * f64::from(i), 1.0 + 0.7 * f64::from(i));
                    let (sin, cos) = (w * t + f64::from(i)).sin_cos();
                    Motion { angle: a * sin, speed: a * w * cos, accel: -a * w * w * sin }
                })
                .collect()
        };
        // Kinetic energy is half of speed times the torque that speed needs
        // as an acceleration, without gravity and without the present spin.
        let kinetic = |m: &[Motion]| {
            let push = |accel: bool| -> Vec<f64> {
                let m: Vec<Motion> = m
                    .iter()
                    .map(|m| Motion { angle: m.angle, speed: 0.0, accel: if accel { m.speed } else { 0.0 } })
                    .collect();
                dynamics.torques(&m, payload)
            };
            let (with, without) = (push(true), push(false));
            (0..6).map(|i| m[i].speed * (with[i] - without[i]) / 2.0).sum::<f64>()
        };
        let power = |t: f64| {
            let m = motion(t);
            let all = dynamics.torques(&m, payload);
            let weight = dynamics.holding_torques(&m.iter().map(|m| m.angle).collect::<Vec<_>>(), payload);
            (0..6).map(|i| (all[i] - weight[i]) * m[i].speed).sum::<f64>()
        };
        for t in [0.0, 0.4, 1.3, 2.9] {
            let h = 1e-5;
            let change = (kinetic(&motion(t + h)) - kinetic(&motion(t - h))) / (2.0 * h);
            assert!((power(t) - change).abs() < 1e-5, "{} is not {change}", power(t));
        }
    }

    #[test]
    fn primitives_face_outwards() {
        for urdf in [
            r#"<box size="1 2 3"/>"#,
            r#"<cylinder radius="1" length="2"/>"#,
            r#"<sphere radius="1"/>"#,
        ] {
            let xml = format!(
                r#"<robot name="r"><link name="a"><visual><geometry>{urdf}</geometry></visual></link></robot>"#
            );
            let robot = urdf_rs::read_from_string(&xml).unwrap();
            let mesh = triangles(&robot.links[0].visual[0].geometry, Path::new(".")).unwrap();
            for [a, b, c] in mesh {
                assert!((b - a).cross(c - a).dot(a + b + c) >= -1e-6, "{urdf}");
            }
        }
    }
}
