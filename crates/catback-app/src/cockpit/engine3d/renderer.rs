//! Thin GL executor for `Scene`: one shader pair, static geometry VBOs, a
//! dynamic color VBO per mesh for live exhaust-cell tints. No scene logic
//! lives here — build_layout/frame_scene are the tested source of truth.

use super::mesh::MeshData;
use super::Scene;
use eframe::glow::{self, HasContext};

const VS: &str = r#"#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_normal;
layout(location = 2) in vec4 a_color;
uniform mat4 u_vp;
uniform mat4 u_model;
out vec3 v_normal;
out vec4 v_color;
void main() {
    v_normal = mat3(u_model) * a_normal;
    v_color = a_color;
    gl_Position = u_vp * u_model * vec4(a_pos, 1.0);
}"#;

const FS: &str = r#"#version 330 core
uniform float u_emissive;
uniform float u_edge;
uniform vec4 u_override; // a < 0 disables the override
in vec3 v_normal;
in vec4 v_color;
out vec4 frag;
const vec3 L = normalize(vec3(0.45, 0.8, 0.35));
void main() {
    vec4 c = (u_override.a >= 0.0) ? u_override : v_color;
    float lit = mix(0.35 + 0.65 * max(dot(normalize(v_normal), L), 0.0),
                    1.0, clamp(u_emissive, 0.0, 1.0));
    vec3 rgb = c.rgb * lit;
    if (u_edge > 0.5) { rgb = min(c.rgb * 1.45 + 0.06, vec3(1.0)); }
    frag = vec4(rgb, c.a);
}"#;

struct GpuMesh {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    cbo: glow::Buffer,
    ebo_tris: glow::Buffer,
    ebo_lines: glow::Buffer,
    n_tris: i32,
    n_lines: i32,
    seg_spans: Vec<(u32, u32)>,
}

pub(crate) struct Renderer {
    program: Option<glow::Program>,
    meshes: Vec<GpuMesh>,
    /// Set by Engine3d on (re)build; uploaded lazily inside the GL callback.
    pub pending_meshes: Option<Vec<MeshData>>,
    /// Set every frame before the paint callback runs.
    pub scene: Option<Scene>,
    /// Latched on any GL error; the UI thread reads it and falls back to 2D.
    pub failed: bool,
}

impl Renderer {
    pub fn new() -> Self {
        Self {
            program: None,
            meshes: Vec::new(),
            pending_meshes: None,
            scene: None,
            failed: false,
        }
    }

    pub fn paint(&mut self, gl: &glow::Context) {
        if self.failed {
            return;
        }
        unsafe {
            if self.program.is_none() {
                match compile(gl) {
                    Ok(p) => self.program = Some(p),
                    Err(e) => {
                        eprintln!("engine3d: shader init failed: {e}");
                        self.failed = true;
                        return;
                    }
                }
            }
            if let Some(datas) = self.pending_meshes.take() {
                for m in self.meshes.drain(..) {
                    gl.delete_vertex_array(m.vao);
                    for b in [m.vbo, m.cbo, m.ebo_tris, m.ebo_lines] {
                        gl.delete_buffer(b);
                    }
                }
                for d in &datas {
                    match upload(gl, d) {
                        Ok(g) => self.meshes.push(g),
                        Err(e) => {
                            eprintln!("engine3d: mesh upload failed: {e}");
                            self.failed = true;
                            return;
                        }
                    }
                }
            }
            let Some(scene) = self.scene.take() else { return };
            let Some(program) = self.program else { return };

            // Stream live exhaust-cell colors into the pipes' color VBOs.
            for (mid, colors) in &scene.color_updates {
                let Some(gm) = self.meshes.get(*mid) else { continue };
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(gm.cbo));
                for (k, &(start, count)) in gm.seg_spans.iter().enumerate() {
                    let Some(col) = colors.get(k) else { break };
                    let one: Vec<u8> = col.iter().flat_map(|f| f.to_ne_bytes()).collect();
                    gl.buffer_sub_data_u8_slice(
                        glow::ARRAY_BUFFER,
                        start as i32 * 16,
                        &one.repeat(count as usize),
                    );
                }
            }

            gl.use_program(Some(program));
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.clear(glow::DEPTH_BUFFER_BIT); // egui_glow scissors us to the panel
            gl.disable(glow::CULL_FACE);
            gl.enable(glow::BLEND);
            gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);
            let u = |n: &str| gl.get_uniform_location(program, n);
            gl.uniform_matrix_4_f32_slice(
                u("u_vp").as_ref(),
                false,
                &scene.view_proj.to_cols_array(),
            );
            // Pass 0: opaque with depth writes; pass 1: translucent without.
            for pass in 0..2 {
                let translucent = pass == 1;
                gl.depth_mask(!translucent);
                for item in scene.items.iter().filter(|i| i.translucent == translucent) {
                    let Some(gm) = self.meshes.get(item.mesh) else { continue };
                    gl.bind_vertex_array(Some(gm.vao));
                    gl.uniform_matrix_4_f32_slice(
                        u("u_model").as_ref(),
                        false,
                        &item.model.to_cols_array(),
                    );
                    gl.uniform_1_f32(u("u_emissive").as_ref(), item.emissive);
                    let ov = item.override_color.unwrap_or([0.0, 0.0, 0.0, -1.0]);
                    gl.uniform_4_f32(u("u_override").as_ref(), ov[0], ov[1], ov[2], ov[3]);
                    gl.uniform_1_f32(u("u_edge").as_ref(), 0.0);
                    gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(gm.ebo_tris));
                    gl.draw_elements(glow::TRIANGLES, gm.n_tris, glow::UNSIGNED_INT, 0);
                    if !translucent && gm.n_lines > 0 {
                        gl.uniform_1_f32(u("u_edge").as_ref(), 1.0);
                        gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(gm.ebo_lines));
                        gl.draw_elements(glow::LINES, gm.n_lines, glow::UNSIGNED_INT, 0);
                    }
                }
            }
            gl.depth_mask(true);
            gl.disable(glow::DEPTH_TEST);
            gl.bind_vertex_array(None);
            // egui_glow re-establishes its own pipeline state after callbacks.
        }
    }
}

unsafe fn compile(gl: &glow::Context) -> Result<glow::Program, String> {
    let program = gl.create_program()?;
    for (kind, src) in [(glow::VERTEX_SHADER, VS), (glow::FRAGMENT_SHADER, FS)] {
        let sh = gl.create_shader(kind)?;
        gl.shader_source(sh, src);
        gl.compile_shader(sh);
        if !gl.get_shader_compile_status(sh) {
            return Err(gl.get_shader_info_log(sh));
        }
        gl.attach_shader(program, sh);
        gl.delete_shader(sh); // deferred by GL until detach/link
    }
    gl.link_program(program);
    if !gl.get_program_link_status(program) {
        return Err(gl.get_program_info_log(program));
    }
    Ok(program)
}

unsafe fn upload(gl: &glow::Context, d: &MeshData) -> Result<GpuMesh, String> {
    let vao = gl.create_vertex_array()?;
    gl.bind_vertex_array(Some(vao));
    let vbo = gl.create_buffer()?;
    let mut inter: Vec<f32> = Vec::with_capacity(d.positions.len() * 6);
    for (p, n) in d.positions.iter().zip(&d.normals) {
        inter.extend([p.x, p.y, p.z, n.x, n.y, n.z]);
    }
    let bytes: Vec<u8> = inter.iter().flat_map(|f| f.to_ne_bytes()).collect();
    gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
    gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &bytes, glow::STATIC_DRAW);
    gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 24, 0);
    gl.enable_vertex_attrib_array(0);
    gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, 24, 12);
    gl.enable_vertex_attrib_array(1);
    let cbo = gl.create_buffer()?;
    let cbytes: Vec<u8> = d
        .colors
        .iter()
        .flatten()
        .flat_map(|f| f.to_ne_bytes())
        .collect();
    gl.bind_buffer(glow::ARRAY_BUFFER, Some(cbo));
    gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &cbytes, glow::DYNAMIC_DRAW);
    gl.vertex_attrib_pointer_f32(2, 4, glow::FLOAT, false, 16, 0);
    gl.enable_vertex_attrib_array(2);
    let idx_bytes = |v: &[u32]| -> Vec<u8> { v.iter().flat_map(|i| i.to_ne_bytes()).collect() };
    let ebo_tris = gl.create_buffer()?;
    gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ebo_tris));
    gl.buffer_data_u8_slice(glow::ELEMENT_ARRAY_BUFFER, &idx_bytes(&d.tris), glow::STATIC_DRAW);
    let ebo_lines = gl.create_buffer()?;
    gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ebo_lines));
    gl.buffer_data_u8_slice(
        glow::ELEMENT_ARRAY_BUFFER,
        &idx_bytes(&d.lines),
        glow::STATIC_DRAW,
    );
    gl.bind_vertex_array(None);
    Ok(GpuMesh {
        vao,
        vbo,
        cbo,
        ebo_tris,
        ebo_lines,
        n_tris: d.tris.len() as i32,
        n_lines: d.lines.len() as i32,
        seg_spans: d.seg_spans.clone(),
    })
}
