//! Draws the robot with OpenGL inside an egui panel.

use std::sync::Arc;

use eframe::glow::{self, HasContext};
use egui_glow::Painter;
use glam::{Mat4, Vec3};

use crate::model::RobotModel;

const VERTEX_SHADER: &str = r#"#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
uniform mat4 view_projection;
uniform mat4 model;
out vec3 world;
out vec3 world_normal;
void main() {
    vec4 p = model * vec4(position, 1.0);
    world = p.xyz;
    world_normal = mat3(model) * normal;
    gl_Position = view_projection * p;
}
"#;

const FRAGMENT_SHADER: &str = r#"#version 330 core
in vec3 world;
in vec3 world_normal;
uniform vec3 eye;
uniform vec4 color;
uniform float glow;
uniform int mode; // 0 = lit surface, 1 = flat colour, 2 = floor that fades out
uniform float fade;
out vec4 fragment;
void main() {
    if (mode == 1) { fragment = color; return; }
    if (mode == 2) {
        float a = color.a * (1.0 - smoothstep(0.35, 1.0, length(world.xy) / fade));
        fragment = vec4(color.rgb * a, a);
        return;
    }
    vec3 n = normalize(world_normal);
    vec3 to_eye = normalize(eye - world);
    if (dot(n, to_eye) < 0.0) n = -n;
    vec3 key = normalize(vec3(0.5, -0.7, 0.9));
    vec3 fill = normalize(vec3(-0.8, 0.3, 0.3));
    float light = 0.30 + 0.12 * n.z + 0.55 * max(dot(n, key), 0.0) + 0.20 * max(dot(n, fill), 0.0);
    float shine = pow(max(dot(n, normalize(key + to_eye)), 0.0), 40.0) * 0.18;
    float rim = pow(1.0 - max(dot(n, to_eye), 0.0), 3.0) * 0.16;
    vec3 accent = vec3(0.357, 0.616, 1.0);
    vec3 base = mix(color.rgb, accent, 0.45 * glow);
    fragment = vec4(base * light + shine + rim * mix(vec3(0.7, 0.8, 1.0), accent, glow), 1.0);
}
"#;

/// Everything that changes from frame to frame.
pub struct Scene {
    pub view_projection: Mat4,
    pub eye: Vec3,
    pub link_poses: Vec<Mat4>,
    /// Link drawn in the accent colour.
    pub highlight: Option<usize>,
    /// Radius of the visible floor.
    pub floor: f32,
}

struct Part {
    link: usize,
    first: i32,
    count: i32,
    color: [f32; 3],
}

pub struct Renderer {
    program: glow::Program,
    robot: (glow::VertexArray, glow::Buffer),
    grid: (glow::VertexArray, glow::Buffer),
    grid_count: i32,
    parts: Vec<Part>,
}

impl Renderer {
    pub fn new(gl: &glow::Context, model: &RobotModel, floor: f32) -> Result<Self, String> {
        let mut vertices: Vec<[f32; 6]> = Vec::new();
        let mut parts = Vec::new();
        for visual in &model.visuals {
            parts.push(Part {
                link: visual.link,
                first: vertices.len() as i32,
                count: visual.vertices.len() as i32,
                color: visual.color,
            });
            vertices.extend_from_slice(&visual.vertices);
        }
        let grid = grid_lines(floor);
        // SAFETY: plain OpenGL calls with the context of the window, which is
        // current on this thread while eframe calls the app.
        unsafe {
            Ok(Self {
                program: compile(gl)?,
                robot: upload(gl, &vertices)?,
                grid: upload(gl, &grid)?,
                grid_count: grid.len() as i32,
                parts,
            })
        }
    }

    pub fn paint(&self, gl: &glow::Context, scene: &Scene) {
        // SAFETY: as above; all objects used here were made by this context.
        unsafe {
            gl.enable(glow::DEPTH_TEST);
            gl.depth_mask(true);
            gl.depth_func(glow::LESS);
            gl.clear_depth_f32(1.0);
            gl.clear(glow::DEPTH_BUFFER_BIT);
            gl.disable(glow::CULL_FACE);
            gl.enable(glow::BLEND);
            gl.blend_func(glow::ONE, glow::ONE_MINUS_SRC_ALPHA);

            gl.use_program(Some(self.program));
            let at = |name| gl.get_uniform_location(self.program, name);
            let (model, color, mode, glow_at) = (at("model"), at("color"), at("mode"), at("glow"));
            let matrix = |location: Option<&glow::UniformLocation>, m: Mat4| {
                gl.uniform_matrix_4_f32_slice(location, false, &m.to_cols_array());
            };
            matrix(at("view_projection").as_ref(), scene.view_projection);
            gl.uniform_3_f32(at("eye").as_ref(), scene.eye.x, scene.eye.y, scene.eye.z);
            gl.uniform_1_f32(at("fade").as_ref(), scene.floor);

            gl.bind_vertex_array(Some(self.robot.0));
            gl.uniform_1_i32(mode.as_ref(), 0);
            for part in &self.parts {
                let [r, g, b] = part.color;
                gl.uniform_4_f32(color.as_ref(), r, g, b, 1.0);
                let lit = scene.highlight == Some(part.link);
                gl.uniform_1_f32(glow_at.as_ref(), f32::from(u8::from(lit)));
                matrix(model.as_ref(), scene.link_poses[part.link]);
                gl.draw_arrays(glow::TRIANGLES, part.first, part.count);
            }

            // Shadow: the robot pressed flat along the direction of the light.
            let flatten = Mat4::from_cols_array(&[
                1.0, 0.0, 0.0, 0.0, //
                0.0, 1.0, 0.0, 0.0, //
                -0.25, 0.35, 0.0, 0.0, //
                0.0, 0.0, -0.001, 1.0,
            ]);
            gl.uniform_1_i32(mode.as_ref(), 1);
            gl.uniform_4_f32(color.as_ref(), 0.030, 0.037, 0.048, 1.0);
            for part in &self.parts {
                matrix(model.as_ref(), flatten * scene.link_poses[part.link]);
                gl.draw_arrays(glow::TRIANGLES, part.first, part.count);
            }

            gl.bind_vertex_array(Some(self.grid.0));
            matrix(model.as_ref(), Mat4::IDENTITY);
            gl.uniform_1_i32(mode.as_ref(), 2);
            gl.uniform_4_f32(color.as_ref(), 0.36, 0.43, 0.54, 0.55);
            gl.draw_arrays(glow::LINES, 0, self.grid_count);

            gl.bind_vertex_array(None);
            gl.use_program(None);
            gl.disable(glow::DEPTH_TEST);
        }
    }

    pub fn destroy(&self, gl: &glow::Context) {
        // SAFETY: the objects are not used after this call.
        unsafe {
            gl.delete_program(self.program);
            for (array, buffer) in [self.robot, self.grid] {
                gl.delete_vertex_array(array);
                gl.delete_buffer(buffer);
            }
        }
    }
}

/// Makes the paint job for egui.
pub fn callback(renderer: Arc<Renderer>, scene: Scene) -> Arc<egui_glow::CallbackFn> {
    Arc::new(egui_glow::CallbackFn::new(move |_info, painter: &Painter| {
        renderer.paint(painter.gl(), &scene);
    }))
}

/// Lines 5 cm apart.
fn grid_lines(floor: f32) -> Vec<[f32; 6]> {
    const SPACING: f32 = 0.05;
    let n = (floor / SPACING).ceil() as i32;
    let end = n as f32 * SPACING;
    let mut out = Vec::new();
    for i in -n..=n {
        let at = i as f32 * SPACING;
        for (x0, y0, x1, y1) in [(at, -end, at, end), (-end, at, end, at)] {
            out.push([x0, y0, 0.0, 0.0, 0.0, 1.0]);
            out.push([x1, y1, 0.0, 0.0, 0.0, 1.0]);
        }
    }
    out
}

unsafe fn upload(
    gl: &glow::Context,
    vertices: &[[f32; 6]],
) -> Result<(glow::VertexArray, glow::Buffer), String> {
    let bytes: Vec<u8> = vertices.iter().flatten().flat_map(|v| v.to_ne_bytes()).collect();
    // SAFETY: the attribute layout matches the 6 floats per vertex in `bytes`.
    unsafe {
        let array = gl.create_vertex_array()?;
        let buffer = gl.create_buffer()?;
        gl.bind_vertex_array(Some(array));
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(buffer));
        gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &bytes, glow::STATIC_DRAW);
        for (index, offset) in [(0, 0), (1, 12)] {
            gl.enable_vertex_attrib_array(index);
            gl.vertex_attrib_pointer_f32(index, 3, glow::FLOAT, false, 24, offset);
        }
        gl.bind_vertex_array(None);
        gl.bind_buffer(glow::ARRAY_BUFFER, None);
        Ok((array, buffer))
    }
}

unsafe fn compile(gl: &glow::Context) -> Result<glow::Program, String> {
    // SAFETY: standard compile and link sequence, errors are checked.
    unsafe {
        let program = gl.create_program()?;
        for (kind, source) in
            [(glow::VERTEX_SHADER, VERTEX_SHADER), (glow::FRAGMENT_SHADER, FRAGMENT_SHADER)]
        {
            let shader = gl.create_shader(kind)?;
            gl.shader_source(shader, source);
            gl.compile_shader(shader);
            if !gl.get_shader_compile_status(shader) {
                return Err(gl.get_shader_info_log(shader));
            }
            gl.attach_shader(program, shader);
            gl.delete_shader(shader);
        }
        gl.link_program(program);
        if !gl.get_program_link_status(program) {
            return Err(gl.get_program_info_log(program));
        }
        Ok(program)
    }
}
