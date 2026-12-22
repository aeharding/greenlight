//! Zero-dependency OpenGL ES 2.0 / Desktop OpenGL 2.1 function loader.
//!
//! Loads only the strict GLES 2.0 core subset (plus optional `OES_EGL_image_external`
//! on Linux ARMv7 Etnaviv) through `GlSurface::get_proc_address`, so `greenlight-kodo`
//! runs identically on:
//! - i.MX6Q Vivante GC2000 (Mesa `etnaviv` / `libGLESv2.so.2`)
//! - macOS Apple Silicon offscreen CGL OpenGL 2.1 (for visual verification & preview)

#![allow(non_camel_case_types, dead_code)]

use core::ffi::{c_char, c_int, c_uint, c_void};

pub type GLenum = c_uint;
pub type GLboolean = u8;
pub type GLbitfield = c_uint;
pub type GLint = c_int;
pub type GLuint = c_uint;
pub type GLsizei = c_int;
pub type GLfloat = f32;
pub type GLsizeiptr = isize;
pub type GLintptr = isize;
pub type GLchar = c_char;

pub const GL_FALSE: GLboolean = 0;
pub const GL_TRUE: GLboolean = 1;

pub const GL_COLOR_BUFFER_BIT: GLbitfield = 0x0000_4000;
pub const GL_TRIANGLES: GLenum = 0x0004;
pub const GL_TRIANGLE_STRIP: GLenum = 0x0005;

pub const GL_BLEND: GLenum = 0x0BE2;
pub const GL_DEPTH_TEST: GLenum = 0x0B71;
pub const GL_CULL_FACE: GLenum = 0x0B44;
pub const GL_SCISSOR_TEST: GLenum = 0x0C11;

pub const GL_ZERO: GLenum = 0;
pub const GL_ONE: GLenum = 1;
pub const GL_SRC_ALPHA: GLenum = 0x0302;
pub const GL_ONE_MINUS_SRC_ALPHA: GLenum = 0x0303;

pub const GL_UNSIGNED_BYTE: GLenum = 0x1401;
pub const GL_UNSIGNED_SHORT_5_6_5: GLenum = 0x8363;
pub const GL_FLOAT: GLenum = 0x1406;

pub const GL_RGB: GLenum = 0x1907;
pub const GL_RGBA: GLenum = 0x1908;
pub const GL_BGRA_EXT: GLenum = 0x80E1;

pub const GL_TEXTURE_2D: GLenum = 0x0DE1;
pub const GL_TEXTURE_EXTERNAL_OES: GLenum = 0x8D65;
pub const GL_TEXTURE0: GLenum = 0x84C0;
pub const GL_TEXTURE1: GLenum = 0x84C1;
pub const GL_TEXTURE_MAG_FILTER: GLenum = 0x2800;
pub const GL_TEXTURE_MIN_FILTER: GLenum = 0x2801;
pub const GL_TEXTURE_WRAP_S: GLenum = 0x2802;
pub const GL_TEXTURE_WRAP_T: GLenum = 0x2803;
pub const GL_LINEAR: GLint = 0x2601;
pub const GL_CLAMP_TO_EDGE: GLint = 0x812F;
pub const GL_UNPACK_ALIGNMENT: GLenum = 0x0CF5;

pub const GL_ARRAY_BUFFER: GLenum = 0x8892;
pub const GL_STATIC_DRAW: GLenum = 0x88E4;
pub const GL_STREAM_DRAW: GLenum = 0x88E0;

pub const GL_FRAGMENT_SHADER: GLenum = 0x8B30;
pub const GL_VERTEX_SHADER: GLenum = 0x8B31;
pub const GL_COMPILE_STATUS: GLenum = 0x8B81;
pub const GL_LINK_STATUS: GLenum = 0x8B82;
pub const GL_INFO_LOG_LENGTH: GLenum = 0x8B84;
pub const GL_VERSION: GLenum = 0x1F02;
pub const GL_RENDERER: GLenum = 0x1F01;
pub const GL_EXTENSIONS: GLenum = 0x1F03;

pub const GL_FRAMEBUFFER: GLenum = 0x8D40;
pub const GL_COLOR_ATTACHMENT0: GLenum = 0x8CE0;
pub const GL_FRAMEBUFFER_COMPLETE: GLenum = 0x8CD5;
pub const GL_NUM_PROGRAM_BINARY_FORMATS_OES: GLenum = 0x87FE;

pub struct Gl {
    pub is_gles: bool,
    pub has_external_oes: bool,
    pub has_program_binary: bool,
    pub has_bgra_ext: bool,

    pub active_texture: unsafe extern "C" fn(GLenum),
    pub attach_shader: unsafe extern "C" fn(GLuint, GLuint),
    pub bind_attrib_location: unsafe extern "C" fn(GLuint, GLuint, *const GLchar),
    pub bind_buffer: unsafe extern "C" fn(GLenum, GLuint),
    pub bind_framebuffer: unsafe extern "C" fn(GLenum, GLuint),
    pub bind_texture: unsafe extern "C" fn(GLenum, GLuint),
    pub blend_func: unsafe extern "C" fn(GLenum, GLenum),
    pub buffer_data: unsafe extern "C" fn(GLenum, GLsizeiptr, *const c_void, GLenum),
    pub buffer_sub_data: unsafe extern "C" fn(GLenum, GLintptr, GLsizeiptr, *const c_void),
    pub check_framebuffer_status: unsafe extern "C" fn(GLenum) -> GLenum,
    pub clear: unsafe extern "C" fn(GLbitfield),
    pub clear_color: unsafe extern "C" fn(GLfloat, GLfloat, GLfloat, GLfloat),
    pub compile_shader: unsafe extern "C" fn(GLuint),
    pub create_program: unsafe extern "C" fn() -> GLuint,
    pub create_shader: unsafe extern "C" fn(GLenum) -> GLuint,
    pub delete_buffers: unsafe extern "C" fn(GLsizei, *const GLuint),
    pub delete_framebuffers: unsafe extern "C" fn(GLsizei, *const GLuint),
    pub delete_program: unsafe extern "C" fn(GLuint),
    pub delete_shader: unsafe extern "C" fn(GLuint),
    pub delete_textures: unsafe extern "C" fn(GLsizei, *const GLuint),
    pub disable: unsafe extern "C" fn(GLenum),
    pub disable_vertex_attrib_array: unsafe extern "C" fn(GLuint),
    pub draw_arrays: unsafe extern "C" fn(GLenum, GLint, GLsizei),
    pub enable: unsafe extern "C" fn(GLenum),
    pub enable_vertex_attrib_array: unsafe extern "C" fn(GLuint),
    pub finish: unsafe extern "C" fn(),
    pub framebuffer_texture_2d: unsafe extern "C" fn(GLenum, GLenum, GLenum, GLuint, GLint),
    pub gen_buffers: unsafe extern "C" fn(GLsizei, *mut GLuint),
    pub gen_framebuffers: unsafe extern "C" fn(GLsizei, *mut GLuint),
    pub gen_textures: unsafe extern "C" fn(GLsizei, *mut GLuint),
    pub get_attrib_location: unsafe extern "C" fn(GLuint, *const GLchar) -> GLint,
    pub get_error: unsafe extern "C" fn() -> GLenum,
    pub get_integer_v: unsafe extern "C" fn(GLenum, *mut GLint),
    pub get_program_info_log: unsafe extern "C" fn(GLuint, GLsizei, *mut GLsizei, *mut GLchar),
    pub get_program_iv: unsafe extern "C" fn(GLuint, GLenum, *mut GLint),
    pub get_shader_info_log: unsafe extern "C" fn(GLuint, GLsizei, *mut GLsizei, *mut GLchar),
    pub get_shader_iv: unsafe extern "C" fn(GLuint, GLenum, *mut GLint),
    pub get_string: unsafe extern "C" fn(GLenum) -> *const u8,
    pub get_uniform_location: unsafe extern "C" fn(GLuint, *const GLchar) -> GLint,
    pub link_program: unsafe extern "C" fn(GLuint),
    pub pixel_store_i: unsafe extern "C" fn(GLenum, GLint),
    pub read_pixels:
        unsafe extern "C" fn(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, *mut c_void),
    pub scissor: unsafe extern "C" fn(GLint, GLint, GLsizei, GLsizei),
    pub shader_source: unsafe extern "C" fn(GLuint, GLsizei, *const *const GLchar, *const GLint),
    pub tex_image_2d: unsafe extern "C" fn(
        GLenum,
        GLint,
        GLint,
        GLsizei,
        GLsizei,
        GLint,
        GLenum,
        GLenum,
        *const c_void,
    ),
    pub tex_parameter_i: unsafe extern "C" fn(GLenum, GLenum, GLint),
    pub tex_sub_image_2d: unsafe extern "C" fn(
        GLenum,
        GLint,
        GLint,
        GLint,
        GLsizei,
        GLsizei,
        GLenum,
        GLenum,
        *const c_void,
    ),
    pub uniform_1f: unsafe extern "C" fn(GLint, GLfloat),
    pub uniform_1i: unsafe extern "C" fn(GLint, GLint),
    pub uniform_2f: unsafe extern "C" fn(GLint, GLfloat, GLfloat),
    pub uniform_3f: unsafe extern "C" fn(GLint, GLfloat, GLfloat, GLfloat),
    pub uniform_4f: unsafe extern "C" fn(GLint, GLfloat, GLfloat, GLfloat, GLfloat),
    pub uniform_matrix_4fv: unsafe extern "C" fn(GLint, GLsizei, GLboolean, *const GLfloat),
    pub use_program: unsafe extern "C" fn(GLuint),
    pub vertex_attrib_pointer:
        unsafe extern "C" fn(GLuint, GLint, GLenum, GLboolean, GLsizei, *const c_void),
    pub viewport: unsafe extern "C" fn(GLint, GLint, GLsizei, GLsizei),
}

impl Gl {
    pub fn load_with<F>(mut loader: F) -> Result<Self, String>
    where
        F: FnMut(&str) -> *const c_void,
    {
        macro_rules! load {
            ($name:literal) => {{
                let p = loader($name);
                if p.is_null() {
                    return Err(format!("Missing required GLES2 symbol: {}", $name));
                }
                #[allow(clippy::missing_transmute_annotations)]
                unsafe {
                    core::mem::transmute(p)
                }
            }};
        }

        // On desktop OpenGL 2.1, framebuffer functions may live under ARB/EXT suffix if core isn't exposed.
        macro_rules! load_fb {
            ($core:literal, $ext:literal) => {{
                let p = loader($core);
                let p = if p.is_null() { loader($ext) } else { p };
                if p.is_null() {
                    return Err(format!("Missing framebuffer symbol: {} / {}", $core, $ext));
                }
                #[allow(clippy::missing_transmute_annotations)]
                unsafe {
                    core::mem::transmute(p)
                }
            }};
        }

        let get_string: unsafe extern "C" fn(GLenum) -> *const u8 = load!("glGetString");

        let version = unsafe { cstr_to_string(get_string(GL_VERSION)) };
        let extensions = unsafe { cstr_to_string(get_string(GL_EXTENSIONS)) };
        let is_gles = version.contains("OpenGL ES");
        let has_external_oes = extensions.contains("GL_OES_EGL_image_external");
        let has_program_binary = extensions.contains("GL_OES_get_program_binary");
        let has_bgra_ext = !is_gles || extensions.contains("GL_EXT_texture_format_BGRA8888");

        Ok(Self {
            is_gles,
            has_external_oes,
            has_program_binary,
            has_bgra_ext,
            active_texture: load!("glActiveTexture"),
            attach_shader: load!("glAttachShader"),
            bind_attrib_location: load!("glBindAttribLocation"),
            bind_buffer: load!("glBindBuffer"),
            bind_framebuffer: load_fb!("glBindFramebuffer", "glBindFramebufferEXT"),
            bind_texture: load!("glBindTexture"),
            blend_func: load!("glBlendFunc"),
            buffer_data: load!("glBufferData"),
            buffer_sub_data: load!("glBufferSubData"),
            check_framebuffer_status: load_fb!(
                "glCheckFramebufferStatus",
                "glCheckFramebufferStatusEXT"
            ),
            clear: load!("glClear"),
            clear_color: load!("glClearColor"),
            compile_shader: load!("glCompileShader"),
            create_program: load!("glCreateProgram"),
            create_shader: load!("glCreateShader"),
            delete_buffers: load!("glDeleteBuffers"),
            delete_framebuffers: load_fb!("glDeleteFramebuffers", "glDeleteFramebuffersEXT"),
            delete_program: load!("glDeleteProgram"),
            delete_shader: load!("glDeleteShader"),
            delete_textures: load!("glDeleteTextures"),
            disable: load!("glDisable"),
            disable_vertex_attrib_array: load!("glDisableVertexAttribArray"),
            draw_arrays: load!("glDrawArrays"),
            enable: load!("glEnable"),
            enable_vertex_attrib_array: load!("glEnableVertexAttribArray"),
            finish: load!("glFinish"),
            framebuffer_texture_2d: load_fb!("glFramebufferTexture2D", "glFramebufferTexture2DEXT"),
            gen_buffers: load!("glGenBuffers"),
            gen_framebuffers: load_fb!("glGenFramebuffers", "glGenFramebuffersEXT"),
            gen_textures: load!("glGenTextures"),
            get_attrib_location: load!("glGetAttribLocation"),
            get_error: load!("glGetError"),
            get_integer_v: load!("glGetIntegerv"),
            get_program_info_log: load!("glGetProgramInfoLog"),
            get_program_iv: load!("glGetProgramiv"),
            get_shader_info_log: load!("glGetShaderInfoLog"),
            get_shader_iv: load!("glGetShaderiv"),
            get_string,
            get_uniform_location: load!("glGetUniformLocation"),
            link_program: load!("glLinkProgram"),
            pixel_store_i: load!("glPixelStorei"),
            read_pixels: load!("glReadPixels"),
            scissor: load!("glScissor"),
            shader_source: load!("glShaderSource"),
            tex_image_2d: load!("glTexImage2D"),
            tex_parameter_i: load!("glTexParameteri"),
            tex_sub_image_2d: load!("glTexSubImage2D"),
            uniform_1f: load!("glUniform1f"),
            uniform_1i: load!("glUniform1i"),
            uniform_2f: load!("glUniform2f"),
            uniform_3f: load!("glUniform3f"),
            uniform_4f: load!("glUniform4f"),
            uniform_matrix_4fv: load!("glUniformMatrix4fv"),
            use_program: load!("glUseProgram"),
            vertex_attrib_pointer: load!("glVertexAttribPointer"),
            viewport: load!("glViewport"),
        })
    }

    pub fn version_string(&self) -> String {
        unsafe { cstr_to_string((self.get_string)(GL_VERSION)) }
    }

    pub fn renderer_string(&self) -> String {
        unsafe { cstr_to_string((self.get_string)(GL_RENDERER)) }
    }

    /// Compile a standalone vertex shader handle for reuse across multiple programs
    /// (caller owns `glDeleteShader` in `Drop`).
    pub fn compile_vertex_shader(&self, label: &str, vert_src: &str) -> Result<GLuint, String> {
        let vs_code = prepare_shader_source(vert_src, self.is_gles);
        self.compile_shader_stage(label, GL_VERTEX_SHADER, &vs_code)
    }

    /// Link a pre-compiled shared vertex shader (`existing_vs`, NOT deleted here) with a newly
    /// compiled fragment shader (`frag_src`). Eliminates redundant vertex-shader compilations
    /// across fullscreen passes on Mesa/Vivante GC2000.
    pub fn compile_program_with_vert(
        &self,
        label: &str,
        existing_vs: GLuint,
        frag_src: &str,
        attribs: &[(GLuint, &str)],
    ) -> Result<GLuint, String> {
        let fs_code = prepare_shader_source(frag_src, self.is_gles);
        let fs = self.compile_shader_stage(label, GL_FRAGMENT_SHADER, &fs_code)?;
        self.link_shaders(label, existing_vs, fs, false, attribs)
    }

    /// Compile and link a GLSL ES 1.00 vertex + fragment shader pair.
    /// On desktop OpenGL 2.1 (non-GLES, e.g., macOS CGL preview host), strips `precision ...;`
    /// qualifiers cleanly while preserving exact GLSL ES 1.00 source on ARMv7 GLES 2.0.
    pub fn compile_program(
        &self,
        label: &str,
        vert_src: &str,
        frag_src: &str,
        attribs: &[(GLuint, &str)],
    ) -> Result<GLuint, String> {
        let vs_code = prepare_shader_source(vert_src, self.is_gles);
        let fs_code = prepare_shader_source(frag_src, self.is_gles);

        let vs = self.compile_shader_stage(label, GL_VERTEX_SHADER, &vs_code)?;
        let fs = match self.compile_shader_stage(label, GL_FRAGMENT_SHADER, &fs_code) {
            Ok(s) => s,
            Err(e) => {
                unsafe { (self.delete_shader)(vs) };
                return Err(e);
            }
        };

        self.link_shaders(label, vs, fs, true, attribs)
    }

    fn link_shaders(
        &self,
        label: &str,
        vs: GLuint,
        fs: GLuint,
        delete_vs: bool,
        attribs: &[(GLuint, &str)],
    ) -> Result<GLuint, String> {
        unsafe {
            let prog = (self.create_program)();
            (self.attach_shader)(prog, vs);
            (self.attach_shader)(prog, fs);
            for &(idx, name) in attribs {
                let mut cbuf = [0u8; 64];
                let n = name.len().min(63);
                cbuf[..n].copy_from_slice(&name.as_bytes()[..n]);
                (self.bind_attrib_location)(prog, idx, cbuf.as_ptr() as *const GLchar);
            }
            (self.link_program)(prog);
            if delete_vs {
                (self.delete_shader)(vs);
            }
            (self.delete_shader)(fs);

            let mut ok: GLint = 0;
            (self.get_program_iv)(prog, GL_LINK_STATUS, &mut ok);
            if ok == 0 {
                let mut len: GLint = 0;
                (self.get_program_iv)(prog, GL_INFO_LOG_LENGTH, &mut len);
                let mut buf = vec![0u8; (len.max(1) as usize).min(4096)];
                let mut out_len: GLsizei = 0;
                (self.get_program_info_log)(
                    prog,
                    buf.len() as GLsizei,
                    &mut out_len,
                    buf.as_mut_ptr() as *mut GLchar,
                );
                (self.delete_program)(prog);
                let msg = String::from_utf8_lossy(&buf[..out_len.max(0) as usize]).into_owned();
                return Err(format!("Program link failed ({label}): {msg}"));
            }
            Ok(prog)
        }
    }

    fn compile_shader_stage(&self, label: &str, kind: GLenum, src: &str) -> Result<GLuint, String> {
        unsafe {
            let sh = (self.create_shader)(kind);
            let ptr = src.as_ptr() as *const GLchar;
            let len = src.len() as GLint;
            (self.shader_source)(sh, 1, &ptr, &len);
            (self.compile_shader)(sh);

            let mut ok: GLint = 0;
            (self.get_shader_iv)(sh, GL_COMPILE_STATUS, &mut ok);
            if ok == 0 {
                let mut log_len: GLint = 0;
                (self.get_shader_iv)(sh, GL_INFO_LOG_LENGTH, &mut log_len);
                let mut buf = vec![0u8; (log_len.max(1) as usize).min(4096)];
                let mut out_len: GLsizei = 0;
                (self.get_shader_info_log)(
                    sh,
                    buf.len() as GLsizei,
                    &mut out_len,
                    buf.as_mut_ptr() as *mut GLchar,
                );
                (self.delete_shader)(sh);
                let stage = if kind == GL_VERTEX_SHADER { "VS" } else { "FS" };
                let msg = String::from_utf8_lossy(&buf[..out_len.max(0) as usize]).into_owned();
                return Err(format!("Shader compile failed ({label} {stage}): {msg}"));
            }
            Ok(sh)
        }
    }

    pub fn uniform_loc(&self, prog: GLuint, name: &str) -> GLint {
        let mut cbuf = [0u8; 64];
        let n = name.len().min(63);
        cbuf[..n].copy_from_slice(&name.as_bytes()[..n]);
        unsafe { (self.get_uniform_location)(prog, cbuf.as_ptr() as *const GLchar) }
    }
}

fn prepare_shader_source(src: &str, is_gles: bool) -> String {
    if is_gles {
        return src.to_string();
    }
    let mut out = String::with_capacity(src.len() + 32);
    out.push_str("#version 120\n");
    for line in src.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with("precision ") && trimmed.ends_with(';') {
            continue;
        }
        if trimmed.starts_with("#version ") {
            continue;
        }
        out.push_str(line);
        out.push('\n');
    }
    out
}

unsafe fn cstr_to_string(ptr: *const u8) -> String {
    if ptr.is_null() {
        return String::new();
    }
    let mut len = 0usize;
    while len < 8192 && unsafe { *ptr.add(len) } != 0 {
        len += 1;
    }
    let slice = unsafe { core::slice::from_raw_parts(ptr, len) };
    String::from_utf8_lossy(slice).into_owned()
}
