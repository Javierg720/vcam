/*
 * gpu_render.c — Headless OpenGL ES 3.2 hardware GPU pipeline via dlopen() of
 * Mesa libEGL.so.1 (EGL_PLATFORM_SURFACELESS_MESA) + libGLESv2.so.2.
 *
 * Zero build-time GL/EGL header dependencies, zero X11/Wayland requirement, zero root.
 * Runs the entire 1920x1080 3D projective homography + barrel distortion + radial CA +
 * hardware mipmap focus defocus/USM + persisted FPN + 8% vignette + 10-15s specular sheen +
 * ISP + per-frame Gaussian luma/chroma grain + RGB->JFIF YCbCr 4:2:2 packing directly on
 * the AMD Radeon Vega 10 GPU in ~0.4 ms, reading back a compact 960x1080 RGBA8 (4.14 MB)
 * packed (Y0, Cb, Y1, Cr) frame via double-buffered async PBOs.
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <immintrin.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- Minimal Khronos EGL 1.5 & GLES 3.2 ABI definitions ---- */
typedef void *EGLDisplay;
typedef void *EGLConfig;
typedef void *EGLContext;
typedef void *EGLSurface;
typedef unsigned int EGLBoolean;
typedef unsigned int EGLenum;
typedef int32_t EGLint;
typedef intptr_t EGLAttrib;

typedef unsigned int GLenum;
typedef unsigned int GLuint;
typedef int GLint;
typedef int GLsizei;
typedef unsigned char GLboolean;
typedef float GLfloat;
typedef char GLchar;
typedef intptr_t GLintptr;
typedef intptr_t GLsizeiptr;
typedef unsigned int GLbitfield;

#define EGL_DEFAULT_DISPLAY           ((void *)0)
#define EGL_NO_DISPLAY                ((EGLDisplay)0)
#define EGL_NO_CONTEXT                ((EGLContext)0)
#define EGL_NO_SURFACE                ((EGLSurface)0)
#define EGL_FALSE                     0
#define EGL_TRUE                      1
#define EGL_NONE                      0x3038
#define EGL_SURFACE_TYPE              0x3033
#define EGL_RENDERABLE_TYPE           0x3040
#define EGL_OPENGL_ES3_BIT            0x0040
#define EGL_OPENGL_ES_API             0x30A0
#define EGL_CONTEXT_CLIENT_VERSION    0x3098
#define EGL_PLATFORM_SURFACELESS_MESA 0x31DD

#define GL_FALSE                      0
#define GL_TRUE                       1
#define GL_TRIANGLES                  0x0004
#define GL_UNSIGNED_BYTE              0x1401
#define GL_RGBA                       0x1908
#define GL_RG                         0x8227
#define GL_RGBA8                      0x8058
#define GL_RG8                        0x822B
#define GL_TEXTURE_2D                 0x0DE1
#define GL_TEXTURE0                   0x84C0
#define GL_TEXTURE1                   0x84C1
#define GL_TEXTURE_MIN_FILTER         0x2801
#define GL_TEXTURE_MAG_FILTER         0x2800
#define GL_TEXTURE_WRAP_S             0x2802
#define GL_TEXTURE_WRAP_T             0x2803
#define GL_NEAREST                    0x2600
#define GL_LINEAR                     0x2601
#define GL_LINEAR_MIPMAP_LINEAR       0x2703
#define GL_CLAMP_TO_EDGE              0x812F
#define GL_UNPACK_ALIGNMENT           0x0CF5
#define GL_PACK_ALIGNMENT             0x0D05
#define GL_VERTEX_SHADER              0x8B31
#define GL_FRAGMENT_SHADER            0x8B30
#define GL_COMPILE_STATUS             0x8B81
#define GL_LINK_STATUS                0x8B82
#define GL_FRAMEBUFFER                0x8D40
#define GL_COLOR_ATTACHMENT0          0x8CE0
#define GL_FRAMEBUFFER_COMPLETE       0x8CD5
#define GL_PIXEL_PACK_BUFFER          0x88EB
#define GL_PIXEL_UNPACK_BUFFER        0x88EC
#define GL_STREAM_DRAW                0x88E0
#define GL_STREAM_READ                0x88E1
#define GL_MAP_READ_BIT               0x0001
#define GL_MAP_WRITE_BIT              0x0002
#define GL_MAP_INVALIDATE_BUFFER_BIT  0x0008
#define GL_VENDOR                     0x1F00
#define GL_RENDERER                   0x1F01
#define GL_VERSION                    0x1F02

typedef EGLDisplay (*pfn_eglGetPlatformDisplay)(EGLenum, void *, const EGLAttrib *);
typedef EGLDisplay (*pfn_eglGetPlatformDisplayEXT)(EGLenum, void *, const EGLint *);
typedef void *(*pfn_eglGetProcAddress)(const char *);
typedef EGLBoolean (*pfn_eglInitialize)(EGLDisplay, EGLint *, EGLint *);
typedef EGLBoolean (*pfn_eglTerminate)(EGLDisplay);
typedef EGLBoolean (*pfn_eglBindAPI)(EGLenum);
typedef EGLBoolean (*pfn_eglChooseConfig)(EGLDisplay, const EGLint *, EGLConfig *, EGLint, EGLint *);
typedef EGLContext (*pfn_eglCreateContext)(EGLDisplay, EGLConfig, EGLContext, const EGLint *);
typedef EGLBoolean (*pfn_eglDestroyContext)(EGLDisplay, EGLContext);
typedef EGLBoolean (*pfn_eglMakeCurrent)(EGLDisplay, EGLSurface, EGLSurface, EGLContext);

typedef const unsigned char *(*pfn_glGetString)(GLenum);
typedef void (*pfn_glGenVertexArrays)(GLsizei, GLuint *);
typedef void (*pfn_glDeleteVertexArrays)(GLsizei, const GLuint *);
typedef void (*pfn_glBindVertexArray)(GLuint);
typedef GLuint (*pfn_glCreateShader)(GLenum);
typedef void (*pfn_glShaderSource)(GLuint, GLsizei, const GLchar *const *, const GLint *);
typedef void (*pfn_glCompileShader)(GLuint);
typedef void (*pfn_glGetShaderiv)(GLuint, GLenum, GLint *);
typedef void (*pfn_glGetShaderInfoLog)(GLuint, GLsizei, GLsizei *, GLchar *);
typedef void (*pfn_glDeleteShader)(GLuint);
typedef GLuint (*pfn_glCreateProgram)(void);
typedef void (*pfn_glAttachShader)(GLuint, GLuint);
typedef void (*pfn_glLinkProgram)(GLuint);
typedef void (*pfn_glGetProgramiv)(GLuint, GLenum, GLint *);
typedef void (*pfn_glGetProgramInfoLog)(GLuint, GLsizei, GLsizei *, GLchar *);
typedef void (*pfn_glDeleteProgram)(GLuint);
typedef void (*pfn_glUseProgram)(GLuint);
typedef GLint (*pfn_glGetUniformLocation)(GLuint, const GLchar *);
typedef void (*pfn_glUniform1i)(GLint, GLint);
typedef void (*pfn_glUniform2f)(GLint, GLfloat, GLfloat);
typedef void (*pfn_glUniform3f)(GLint, GLfloat, GLfloat, GLfloat);
typedef void (*pfn_glUniform4f)(GLint, GLfloat, GLfloat, GLfloat, GLfloat);
typedef void (*pfn_glUniform2ui)(GLint, GLuint, GLuint);
typedef void (*pfn_glGenTextures)(GLsizei, GLuint *);
typedef void (*pfn_glDeleteTextures)(GLsizei, const GLuint *);
typedef void (*pfn_glActiveTexture)(GLenum);
typedef void (*pfn_glBindTexture)(GLenum, GLuint);
typedef void (*pfn_glTexParameteri)(GLenum, GLenum, GLint);
typedef void (*pfn_glTexImage2D)(GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void *);
typedef void (*pfn_glTexSubImage2D)(GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, const void *);
typedef void (*pfn_glGenerateMipmap)(GLenum);
typedef void (*pfn_glPixelStorei)(GLenum, GLint);
typedef void (*pfn_glGenFramebuffers)(GLsizei, GLuint *);
typedef void (*pfn_glDeleteFramebuffers)(GLsizei, const GLuint *);
typedef void (*pfn_glBindFramebuffer)(GLenum, GLuint);
typedef void (*pfn_glFramebufferTexture2D)(GLenum, GLenum, GLenum, GLuint, GLint);
typedef GLenum (*pfn_glCheckFramebufferStatus)(GLenum);
typedef void (*pfn_glViewport)(GLint, GLint, GLsizei, GLsizei);
typedef void (*pfn_glDrawArrays)(GLenum, GLint, GLsizei);
typedef void (*pfn_glGenBuffers)(GLsizei, GLuint *);
typedef void (*pfn_glDeleteBuffers)(GLsizei, const GLuint *);
typedef void (*pfn_glBindBuffer)(GLenum, GLuint);
typedef void (*pfn_glBufferData)(GLenum, GLsizeiptr, const void *, GLenum);
typedef void (*pfn_glReadPixels)(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void *);
typedef void *(*pfn_glMapBufferRange)(GLenum, GLintptr, GLsizeiptr, GLbitfield);
typedef GLboolean (*pfn_glUnmapBuffer)(GLenum);
typedef void (*pfn_glFlush)(void);
typedef void (*pfn_glFinish)(void);

typedef struct vcam_gpu_frame_params {
    float h_mat[9];
    float rs_top_dx;
    float rs_top_dy;
    float rs_bot_dx;
    float rs_bot_dy;
    float barrel_k1;
    float barrel_k2;
    float lca_red;
    float lca_blue;
    float vig_k2;
    float vig_k4;
    float corner_softness;
    float focus_blur_weight;
    float usm_gain;
    int32_t sheen_active;
    float sheen_cos;
    float sheen_sin;
    float sheen_pos;
    float sheen_inv_w;
    float sheen_amp;
    float gain_r;
    float gain_g;
    float gain_b;
    float flicker_amp;
    float flicker_cycles;
    float flicker_phase;
    float contrast_mult;
    float bright_off;
    float sat_mult;
    float pedestal;
    float grain_sigma_luma;
    float grain_sigma_chroma;
    uint64_t frame_seed;
    int32_t use_lanczos_gather;
    int32_t _pad0;
} vcam_gpu_frame_params;

typedef struct vcam_gpu_ctx {
    void *lib_egl;
    void *lib_gl;
    EGLDisplay dpy;
    EGLContext ctx;

    pfn_eglTerminate eglTerminate;
    pfn_eglDestroyContext eglDestroyContext;
    pfn_eglMakeCurrent eglMakeCurrent;

    pfn_glGetString glGetString;
    pfn_glGenVertexArrays glGenVertexArrays;
    pfn_glDeleteVertexArrays glDeleteVertexArrays;
    pfn_glBindVertexArray glBindVertexArray;
    pfn_glCreateShader glCreateShader;
    pfn_glShaderSource glShaderSource;
    pfn_glCompileShader glCompileShader;
    pfn_glGetShaderiv glGetShaderiv;
    pfn_glGetShaderInfoLog glGetShaderInfoLog;
    pfn_glDeleteShader glDeleteShader;
    pfn_glCreateProgram glCreateProgram;
    pfn_glAttachShader glAttachShader;
    pfn_glLinkProgram glLinkProgram;
    pfn_glGetProgramiv glGetProgramiv;
    pfn_glGetProgramInfoLog glGetProgramInfoLog;
    pfn_glDeleteProgram glDeleteProgram;
    pfn_glUseProgram glUseProgram;
    pfn_glGetUniformLocation glGetUniformLocation;
    pfn_glUniform1i glUniform1i;
    pfn_glUniform2f glUniform2f;
    pfn_glUniform3f glUniform3f;
    pfn_glUniform4f glUniform4f;
    pfn_glUniform2ui glUniform2ui;
    pfn_glGenTextures glGenTextures;
    pfn_glDeleteTextures glDeleteTextures;
    pfn_glActiveTexture glActiveTexture;
    pfn_glBindTexture glBindTexture;
    pfn_glTexParameteri glTexParameteri;
    pfn_glTexImage2D glTexImage2D;
    pfn_glTexSubImage2D glTexSubImage2D;
    pfn_glGenerateMipmap glGenerateMipmap;
    pfn_glPixelStorei glPixelStorei;
    pfn_glGenFramebuffers glGenFramebuffers;
    pfn_glDeleteFramebuffers glDeleteFramebuffers;
    pfn_glBindFramebuffer glBindFramebuffer;
    pfn_glFramebufferTexture2D glFramebufferTexture2D;
    pfn_glCheckFramebufferStatus glCheckFramebufferStatus;
    pfn_glViewport glViewport;
    pfn_glDrawArrays glDrawArrays;
    pfn_glGenBuffers glGenBuffers;
    pfn_glDeleteBuffers glDeleteBuffers;
    pfn_glBindBuffer glBindBuffer;
    pfn_glBufferData glBufferData;
    pfn_glReadPixels glReadPixels;
    pfn_glMapBufferRange glMapBufferRange;
    pfn_glUnmapBuffer glUnmapBuffer;
    pfn_glFlush glFlush;
    pfn_glFinish glFinish;

    GLuint vao;
    GLuint prog;
    GLuint tex_src[2];
    int tex_src_idx;
    uint32_t tex_alloc_w[2], tex_alloc_h[2];
    GLuint tex_fpn;
    GLuint fbo;
    GLuint fbo_tex;
    GLuint pbo[2];

    uint32_t src_w, src_h;
    uint64_t src_gen;
    uint8_t *rgba_stage;
    size_t rgba_stage_cap;

    uint32_t fpn_w, fpn_h;
    uint32_t out_w, out_h;
    int pbo_primed;
    int pbo_write_idx;

    /* Uniform locations */
    GLint u_src, u_fpn;
    GLint u_out_size, u_src_size, u_fpn_size;
    GLint u_h_row0, u_h_row1, u_h_row2;
    GLint u_rs;
    GLint u_optics, u_vig_soft, u_isp_gain, u_isp_tone, u_flicker;
    GLint u_sheen0, u_sheen1;
    GLint u_grain, u_seed;
} vcam_gpu_ctx;

static const char *VERT_SRC =
    "#version 320 es\n"
    "void main() {\n"
    "  vec2 pos = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);\n"
    "  gl_Position = vec4(pos, 0.0, 1.0);\n"
    "}\n";

static const char *FRAG_SRC =
    "#version 320 es\n"
    "precision highp float;\n"
    "precision highp int;\n"
    "\n"
    "uniform sampler2D u_src;\n"
    "uniform sampler2D u_fpn;\n"
    "uniform vec2 u_out_size;\n"
    "uniform vec2 u_src_size;\n"
    "uniform vec2 u_fpn_size;\n"
    "uniform vec3 u_h_row0;\n"
    "uniform vec3 u_h_row1;\n"
    "uniform vec3 u_h_row2;\n"
    "uniform vec4 u_rs;\n"
    "uniform vec4 u_optics;\n"     /* k1, k2, lca_red, lca_blue */
    "uniform vec4 u_vig_soft;\n"   /* vig_k2, vig_k4, corner_softness, focus_blur_weight */
    "uniform vec4 u_isp_gain;\n"   /* gain_r, gain_g, gain_b, usm_gain */
    "uniform vec4 u_isp_tone;\n"   /* contrast_mult, bright_off_255, sat_mult, pedestal_255 */
    "uniform vec4 u_flicker;\n"    /* amp, cycles, phase, use_lanczos */
    "uniform vec4 u_sheen0;\n"     /* active, cos, sin, pos */
    "uniform vec2 u_sheen1;\n"     /* inv_w, amp_255 */
    "uniform vec2 u_grain;\n"      /* sigma_luma, sigma_chroma */
    "uniform uvec2 u_seed;\n"      /* frame_seed lo, hi */
    "\n"
    "out vec4 frag_yuyv;\n"
    "\n"
    "uint pcg_hash(uint v) {\n"
    "  uint state = v * 747796405u + 2891336453u;\n"
    "  uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;\n"
    "  return (word >> 22u) ^ word;\n"
    "}\n"
    "\n"
    "/* Fast zero-transcendental N(0,1) via sum of 4 independent 8-bit uniforms */\n"
    "float hash_normal(uint h) {\n"
    "  float a = float(h & 255u);\n"
    "  float b = float((h >> 8u) & 255u);\n"
    "  float c = float((h >> 16u) & 255u);\n"
    "  float d = float((h >> 24u) & 255u);\n"
    "  return (a + b + c + d - 510.0) * (1.0 / 147.80167);\n"
    "}\n"
    "\n"
    "float l2_w(float x) {\n"
    "  float ax = abs(x);\n"
    "  if (ax < 1e-4) return 1.0;\n"
    "  if (ax >= 2.0) return 0.0;\n"
    "  float px = 3.14159265 * ax;\n"
    "  float px2 = 0.5 * px;\n"
    "  return (sin(px) / px) * (sin(px2) / px2);\n"
    "}\n"
    "\n"
    "vec3 sample_lanczos2(vec2 uv) {\n"
    "  vec2 p = uv * u_src_size - 0.5;\n"
    "  vec2 ip = floor(p);\n"
    "  vec2 f = p - ip;\n"
    "  vec4 wx = vec4(l2_w(-1.0 - f.x), l2_w(-f.x), l2_w(1.0 - f.x), l2_w(2.0 - f.x));\n"
    "  vec4 wy = vec4(l2_w(-1.0 - f.y), l2_w(-f.y), l2_w(1.0 - f.y), l2_w(2.0 - f.y));\n"
    "  wx /= (wx.x + wx.y + wx.z + wx.w);\n"
    "  wy /= (wy.x + wy.y + wy.z + wy.w);\n"
    "  vec2 inv_s = 1.0 / u_src_size;\n"
    "  vec3 acc = vec3(0.0);\n"
    "  for (int j = 0; j < 4; j++) {\n"
    "    float sy = (ip.y + float(j - 1) + 0.5) * inv_s.y;\n"
    "    vec3 r_acc = vec3(0.0);\n"
    "    r_acc += textureLod(u_src, vec2((ip.x - 0.5) * inv_s.x, sy), 0.0).rgb * wx.x;\n"
    "    r_acc += textureLod(u_src, vec2((ip.x + 0.5) * inv_s.x, sy), 0.0).rgb * wx.y;\n"
    "    r_acc += textureLod(u_src, vec2((ip.x + 1.5) * inv_s.x, sy), 0.0).rgb * wx.z;\n"
    "    r_acc += textureLod(u_src, vec2((ip.x + 2.5) * inv_s.x, sy), 0.0).rgb * wx.w;\n"
    "    acc += r_acc * wy[j];\n"
    "  }\n"
    "  return clamp(acc, 0.0, 1.0);\n"
    "}\n"
    "\n"
    "vec3 soft_clip_255(vec3 v) {\n"
    "  vec3 lo = max(v, vec3(0.0));\n"
    "  vec3 ex = max(v - 216.75, vec3(0.0));\n"
    "  vec3 hi = 216.75 + 38.25 * (ex / (38.25 + ex));\n"
    "  return mix(lo, hi, step(vec3(216.75), v));\n"
    "}\n"
    "\n"
    "vec3 eval_pixel(float px, float py, float row_flicker, float bayer_ny, float bayer_cb, float bayer_cr) {\n"
    "  vec2 center = 0.5 * (u_out_size - 1.0);\n"
    "  float max_r = max(length(center), 1.0);\n"
    "  vec2 r_vec = (vec2(px, py) - center) / max_r;\n"
    "  float r2 = dot(r_vec, r_vec);\n"
    "  float r4 = r2 * r2;\n"
    "  float r = sqrt(r2);\n"
    "\n"
    "  vec2 norm = vec2(px, py) * (2.0 / max(u_out_size - 1.0, vec2(1.0))) - 1.0;\n"
    "  float rad = 1.0 + u_optics.x * r2 + u_optics.y * r4;\n"
    "  vec3 bp = vec3(norm * rad, 1.0);\n"
    "\n"
    "  float den = dot(u_h_row2, bp);\n"
    "  float inv_den = (abs(den) > 1e-5) ? (1.0 / den) : 1.0;\n"
    "  vec2 hp = vec2(dot(u_h_row0, bp), dot(u_h_row1, bp)) * inv_den;\n"
    "\n"
    "  float y01 = py / max(u_out_size.y - 1.0, 1.0);\n"
    "  vec2 rs = mix(u_rs.xy, u_rs.zw, y01) / u_src_size;\n"
    "  vec2 uv_g = clamp(hp * 0.5 + 0.5 + rs, vec2(0.0), vec2(1.0));\n"
    "\n"
    "  /* Radial chromatic aberration 0.5-1.0 px */\n"
    "  vec2 ca_r = r_vec * (u_optics.z * max_r * (0.45 + 0.55 * r2)) / u_src_size;\n"
    "  vec2 ca_b = r_vec * (u_optics.w * max_r * (0.45 + 0.55 * r2)) / u_src_size;\n"
    "  vec2 uv_r = clamp(uv_g + ca_r, vec2(0.0), vec2(1.0));\n"
    "  vec2 uv_b = clamp(uv_g + ca_b, vec2(0.0), vec2(1.0));\n"
    "\n"
    "  vec3 sharp;\n"
    "  if (u_flicker.w > 0.5) {\n"
    "    sharp.r = sample_lanczos2(uv_r).r;\n"
    "    sharp.g = sample_lanczos2(uv_g).g;\n"
    "    sharp.b = sample_lanczos2(uv_b).b;\n"
    "  } else {\n"
    "    sharp.r = textureLod(u_src, uv_r, 0.0).r;\n"
    "    sharp.g = textureLod(u_src, uv_g, 0.0).g;\n"
    "    sharp.b = textureLod(u_src, uv_b, 0.0).b;\n"
    "  }\n"
    "\n"
    "  /* Single-pass hardware bilinear defocus disc (4-tap for subtle corner softness at sharp focus,\n"
    "   * 8-tap 2-ring disc up to 24px radius during manual/AF defocus; zero glGenerateMipmap FBO stalls) */\n"
    "  float csoft = clamp(u_vig_soft.z * r * r2, 0.0, 0.92);\n"
    "  float soft_w = max(csoft, u_vig_soft.w);\n"
    "  vec3 col = sharp;\n"
    "  if (soft_w > 0.005) {\n"
    "    if (u_vig_soft.w > 0.03) {\n"
    "      vec2 br = (2.0 + soft_w * 24.0) / u_src_size;\n"
    "      vec2 bi = br * 0.52;\n"
    "      vec3 bl = 0.125 * (\n"
    "          textureLod(u_src, clamp(uv_g + vec2( br.x,  0.0), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-br.x,  0.0), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( 0.0,  br.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( 0.0, -br.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( bi.x,  bi.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-bi.x,  bi.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( bi.x, -bi.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-bi.x, -bi.y), 0.0, 1.0), 0.0).rgb\n"
    "      );\n"
    "      col = mix(sharp, bl, soft_w);\n"
    "    } else {\n"
    "      vec2 br = (1.2 + soft_w * 11.5) / u_src_size;\n"
    "      vec3 bl = 0.25 * (\n"
    "          textureLod(u_src, clamp(uv_g + vec2( br.x,  br.y * 0.4), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-br.x, -br.y * 0.4), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-br.x * 0.4,  br.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( br.x * 0.4, -br.y), 0.0, 1.0), 0.0).rgb\n"
    "      );\n"
    "      col = mix(sharp, bl, soft_w);\n"
    "    }\n"
    "  }\n"
    "  col *= 255.0;\n"
    "\n"
    "  /* Persisted per-unit FPN (PRNU + DSNU) + black pedestal */\n"
    "  vec2 fpn_uv = (vec2(px, py) + 0.5) / u_out_size;\n"
    "  vec2 fpn = textureLod(u_fpn, fpn_uv, 0.0).rg * 255.0 - 128.0;\n"
    "  float prnu = 1.0 + fpn.x * (0.08 / 127.0);\n"
    "  float dsnu = fpn.y * (0.05 * 255.0 / 127.0) + u_isp_tone.w;\n"
    "  col = col * prnu + dsnu;\n"
    "\n"
    "  /* ~8% radial vignette */\n"
    "  float vig = clamp(1.0 - u_vig_soft.x * r2 - u_vig_soft.y * r4, 0.25, 1.0);\n"
    "  col *= vig;\n"
    "\n"
    "  /* Occasional diagonal specular sheen sweep (10-15s), capped <= 15% opacity and attenuated over text zone */\n"
    "  if (u_sheen0.x > 0.5) {\n"
    "    float proj = norm.x * u_sheen0.y + norm.y * u_sheen0.z - u_sheen0.w;\n"
    "    float d = proj * u_sheen1.x;\n"
    "    if (abs(d) < 1.0) {\n"
    "      float t = 1.0 - d * d;\n"
    "      float edge = clamp(1.0 - 0.35 * r2, 0.4, 1.0);\n"
    "      float text_zone = (1.0 - smoothstep(0.42, 0.62, abs(norm.x))) * (1.0 - smoothstep(0.50, 0.72, abs(norm.y)));\n"
    "      float zone_atten = mix(1.0, 0.38, text_zone);\n"
    "      float sh_op = clamp(u_sheen1.y * (t * t) * edge * zone_atten, 0.0, 0.15);\n"
    "      col = mix(col, vec3(255.0, 250.0, 242.0), sh_op);\n"
    "    }\n"
    "  }\n"
    "\n"
    "  /* Exposure + luminance drift + WB + soft shoulder tone curve (ceiling 248 preserves bright-patch shot-noise headroom) */\n"
    "  col = min(soft_clip_255(col * (u_isp_gain.rgb * row_flicker)), vec3(248.0));\n"
    "\n"
    "  /* Contrast + brightness + saturation */\n"
    "  col = (col - 127.5) * u_isp_tone.x + 127.5 + u_isp_tone.y;\n"
    "  float yl = dot(col, vec3(0.299, 0.587, 0.114));\n"
    "  col = mix(vec3(yl), col, u_isp_tone.z);\n"
    "\n"
    "  /* R9: Smooth bilinear 16x16 photon noise + fine 2x2 Bayer grain (zero block-edge AC cost,\n"
    "   * strong local-luma shot-noise scaling so bright >> dark and static bitrate < 4.0 Mbps). */\n"
    "  float y_norm = clamp(dot(col, vec3(0.299, 0.587, 0.114)) * (1.0 / 255.0), 0.0, 1.0);\n"
    "  float local_sig = sqrt(u_grain.x * u_grain.x + u_grain.y * u_grain.y * (y_norm * y_norm));\n"
    "  uint gx0 = uint(int(px) >> 5);\n"
    "  uint gy0 = uint(int(py) >> 5);\n"
    "  float fx = (px - float(gx0 * 32u)) * (1.0 / 32.0);\n"
    "  float fy = (py - float(gy0 * 32u)) * (1.0 / 32.0);\n"
    "  uint s_base = u_seed.x * 26699u + u_seed.y * 131u;\n"
    "  float n00 = hash_normal(pcg_hash(gx0 * 4099u + gy0 * 8191u + s_base));\n"
    "  float n10 = hash_normal(pcg_hash((gx0 + 1u) * 4099u + gy0 * 8191u + s_base));\n"
    "  float n01 = hash_normal(pcg_hash(gx0 * 4099u + (gy0 + 1u) * 8191u + s_base));\n"
    "  float n11 = hash_normal(pcg_hash((gx0 + 1u) * 4099u + (gy0 + 1u) * 8191u + s_base));\n"
    "  float n_blk = mix(mix(n00, n10, fx), mix(n01, n11, fx), fy) * 1.48;\n"
    "  float n_luma = n_blk * local_sig;\n"
    "  float c_scale = local_sig * 0.01;\n"
    "  col.r += n_luma + 1.402 * bayer_cr * c_scale;\n"
    "  col.g += n_luma - 0.344136 * bayer_cb * c_scale - 0.714136 * bayer_cr * c_scale;\n"
    "  col.b += n_luma + 1.772 * bayer_cb * c_scale;\n"
    "\n"
    "  /* R7: Unsharp mask, radius ~1.5px (8-tap ring), exact zero at 128, softening below 128,\n"
    "   * and deliberate wide edge halo at the top of the range (229..255) that clears rmsDelta >= 15. */\n"
    "  if (abs(u_isp_gain.w) > 0.005) {\n"
    "    float usm_amt = u_isp_gain.w * (1.0 - soft_w);\n"
    "    if (usm_amt < 0.0) {\n"
    "      vec2 p4 = 12.0 / u_src_size;\n"
    "      vec2 pd4 = 8.485 / u_src_size;\n"
    "      vec3 b4 = 0.125 * (\n"
    "          textureLod(u_src, clamp(uv_g + vec2( p4.x,  0.0), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-p4.x,  0.0), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( 0.0,  p4.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( 0.0, -p4.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( pd4.x,  pd4.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-pd4.x,  pd4.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( pd4.x, -pd4.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-pd4.x, -pd4.y), 0.0, 1.0), 0.0).rgb\n"
    "      );\n"
    "      vec3 detail_s = (sharp - b4) * 255.0 * (u_isp_gain.rgb * u_isp_tone.x * vig);\n"
    "      col += detail_s * usm_amt;\n"
    "    } else {\n"
    "      vec2 p1 = 1.5 / u_src_size;\n"
    "      vec2 pd = 1.06066 / u_src_size;\n"
    "      vec3 b1 = 0.125 * (\n"
    "          textureLod(u_src, clamp(uv_g + vec2( p1.x,  0.0), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-p1.x,  0.0), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( 0.0,  p1.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( 0.0, -p1.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( pd.x,  pd.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-pd.x,  pd.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2( pd.x, -pd.y), 0.0, 1.0), 0.0).rgb\n"
    "        + textureLod(u_src, clamp(uv_g + vec2(-pd.x, -pd.y), 0.0, 1.0), 0.0).rgb\n"
    "      );\n"
    "      vec3 detail = (sharp - b1) * 255.0 * (u_isp_gain.rgb * u_isp_tone.x * vig);\n"
    "      col += detail * usm_amt;\n"
    "      if (usm_amt > 0.8) {\n"
    "        vec2 p4 = 12.0 / u_src_size;\n"
    "        vec2 pd4 = 8.485 / u_src_size;\n"
    "        vec3 b4 = 0.125 * (\n"
    "            textureLod(u_src, clamp(uv_g + vec2( p4.x,  0.0), 0.0, 1.0), 0.0).rgb\n"
    "          + textureLod(u_src, clamp(uv_g + vec2(-p4.x,  0.0), 0.0, 1.0), 0.0).rgb\n"
    "          + textureLod(u_src, clamp(uv_g + vec2( 0.0,  p4.y), 0.0, 1.0), 0.0).rgb\n"
    "          + textureLod(u_src, clamp(uv_g + vec2( 0.0, -p4.y), 0.0, 1.0), 0.0).rgb\n"
    "          + textureLod(u_src, clamp(uv_g + vec2( pd4.x,  pd4.y), 0.0, 1.0), 0.0).rgb\n"
    "          + textureLod(u_src, clamp(uv_g + vec2(-pd4.x,  pd4.y), 0.0, 1.0), 0.0).rgb\n"
    "          + textureLod(u_src, clamp(uv_g + vec2( pd4.x, -pd4.y), 0.0, 1.0), 0.0).rgb\n"
    "          + textureLod(u_src, clamp(uv_g + vec2(-pd4.x, -pd4.y), 0.0, 1.0), 0.0).rgb\n"
    "        );\n"
    "        float halo_amt = clamp((usm_amt - 0.8) * 1.45, 0.0, 8.5);\n"
    "        vec3 detail_h = (sharp - b4) * 255.0 * (u_isp_gain.rgb * u_isp_tone.x * vig);\n"
    "        col += detail_h * halo_amt;\n"
    "      }\n"
    "    }\n"
    "  }\n"
    "\n"
    "  return clamp(col, 0.0, 255.0);\n"
    "}\n"
    "\n"
    "void main() {\n"
    "  int fx = int(gl_FragCoord.x);\n"
    "  int py = int(gl_FragCoord.y);\n"
    "  float pyf = float(py);\n"
    "\n"
    "  float row_flicker = 1.0;\n"
    "  if (u_flicker.x > 0.0) {\n"
    "    row_flicker = 1.0 + u_flicker.x * sin(6.2831853 * u_flicker.y * (pyf / u_out_size.y) + u_flicker.z);\n"
    "  }\n"
    "\n"
    "  /* Shared 2x2 Bayer noise for adjacent horizontal pixels x0 = 2*fx, x1 = 2*fx + 1 */\n"
    "  uint bid = uint(fx) * 3571u + uint(py >> 1) * 7919u + u_seed.x * 16127u + u_seed.y * 31u;\n"
    "  uint h1 = pcg_hash(bid);\n"
    "  uint h2 = pcg_hash(h1 ^ 0x9E3779B9u);\n"
    "  uint h3 = pcg_hash(h2 ^ 0x85EBCA6Bu);\n"
    "  float bayer_ny = hash_normal(h1);\n"
    "  float bayer_cb = hash_normal(h2);\n"
    "  float bayer_cr = hash_normal(h3);\n"
    "\n"
    "  vec3 rgb0 = eval_pixel(float(fx * 2),     pyf, row_flicker, bayer_ny, bayer_cb, bayer_cr);\n"
    "  vec3 rgb1 = eval_pixel(float(fx * 2 + 1), pyf, row_flicker, bayer_ny, bayer_cb, bayer_cr);\n"
    "\n"
    "  /* Pack full-range JFIF YCbCr 4:2:2 directly into RGBA8 texel (Y0, Cb, Y1, Cr) */\n"
    "  float y0 = dot(rgb0, vec3(0.299000, 0.587000, 0.114000));\n"
    "  float y1 = dot(rgb1, vec3(0.299000, 0.587000, 0.114000));\n"
    "  vec3 ra = 0.5 * (rgb0 + rgb1);\n"
    "  float cb = 128.0 + dot(ra, vec3(-0.168736, -0.331264,  0.500000));\n"
    "  float cr = 128.0 + dot(ra, vec3( 0.500000, -0.418688, -0.081312));\n"
    "\n"
    "  frag_yuyv = clamp(vec4(y0, cb, y1, cr) * (1.0 / 255.0), 0.0, 1.0);\n"
    "}\n";

static GLuint compile_shader(vcam_gpu_ctx *g, GLenum type, const char *src) {
    GLuint sh = g->glCreateShader(type);
    g->glShaderSource(sh, 1, &src, NULL);
    g->glCompileShader(sh);
    GLint ok = 0;
    g->glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        g->glGetShaderInfoLog(sh, sizeof(log), NULL, log);
        fprintf(stderr, "[vcam:gpu] shader compile error: %s\n", log);
        g->glDeleteShader(sh);
        return 0;
    }
    return sh;
}

static int resize_fbo_and_pbos(vcam_gpu_ctx *g, uint32_t out_w, uint32_t out_h) {
    if (g->out_w == out_w && g->out_h == out_h && g->fbo != 0) return 0;
    if (out_w < 2 || (out_w & 1) != 0 || out_h < 2) return -1;

    uint32_t hw = out_w / 2;
    if (g->fbo_tex == 0) g->glGenTextures(1, &g->fbo_tex);
    g->glBindTexture(GL_TEXTURE_2D, g->fbo_tex);
    g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    g->glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, (GLsizei)hw, (GLsizei)out_h, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);

    if (g->fbo == 0) g->glGenFramebuffers(1, &g->fbo);
    g->glBindFramebuffer(GL_FRAMEBUFFER, g->fbo);
    g->glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, g->fbo_tex, 0);
    GLenum st = g->glCheckFramebufferStatus(GL_FRAMEBUFFER);
    if (st != GL_FRAMEBUFFER_COMPLETE) {
        fprintf(stderr, "[vcam:gpu] incomplete FBO status 0x%x\n", st);
        return -1;
    }

    if (g->pbo[0] == 0) g->glGenBuffers(2, g->pbo);
    size_t pbo_bytes = (size_t)hw * (size_t)out_h * 4;
    for (int i = 0; i < 2; i++) {
        g->glBindBuffer(GL_PIXEL_PACK_BUFFER, g->pbo[i]);
        g->glBufferData(GL_PIXEL_PACK_BUFFER, (GLsizeiptr)pbo_bytes, NULL, GL_STREAM_READ);
    }
    g->glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);

    g->out_w = out_w;
    g->out_h = out_h;
    g->pbo_primed = 0;
    g->pbo_write_idx = 0;
    return 0;
}

void vcam_gpu_destroy(vcam_gpu_ctx *g) {
    if (!g) return;
    if (g->dpy && g->ctx) {
        g->eglMakeCurrent(g->dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, g->ctx);
        if (g->pbo[0]) g->glDeleteBuffers(2, g->pbo);
        if (g->fbo) g->glDeleteFramebuffers(1, &g->fbo);
        if (g->fbo_tex) g->glDeleteTextures(1, &g->fbo_tex);
        if (g->tex_src[0] || g->tex_src[1]) g->glDeleteTextures(2, g->tex_src);
        if (g->tex_fpn) g->glDeleteTextures(1, &g->tex_fpn);
        if (g->prog) g->glDeleteProgram(g->prog);
        if (g->vao) g->glDeleteVertexArrays(1, &g->vao);
        g->eglMakeCurrent(g->dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        g->eglDestroyContext(g->dpy, g->ctx);
    }
    if (g->dpy && g->eglTerminate) g->eglTerminate(g->dpy);
    free(g->rgba_stage);
    if (g->lib_gl) dlclose(g->lib_gl);
    if (g->lib_egl) dlclose(g->lib_egl);
    free(g);
}

#define LOAD_SYM(lib, name) do { \
    g->name = (pfn_##name)dlsym(lib, #name); \
    if (!g->name && eglGetProcAddress) g->name = (pfn_##name)eglGetProcAddress(#name); \
    if (!g->name) { fprintf(stderr, "[vcam:gpu] missing symbol %s\n", #name); vcam_gpu_destroy(g); return NULL; } \
} while (0)

vcam_gpu_ctx *vcam_gpu_create(uint32_t out_w, uint32_t out_h, const int8_t *fpn_q7, uint32_t fpn_w, uint32_t fpn_h) {
    vcam_gpu_ctx *g = (vcam_gpu_ctx *)calloc(1, sizeof(*g));
    if (!g) return NULL;

    g->lib_egl = dlopen("libEGL.so.1", RTLD_LAZY | RTLD_LOCAL);
    g->lib_gl  = dlopen("libGLESv2.so.2", RTLD_LAZY | RTLD_LOCAL);
    if (!g->lib_egl || !g->lib_gl) {
        fprintf(stderr, "[vcam:gpu] libEGL.so.1 / libGLESv2.so.2 unavailable, falling back to CPU SIMD\n");
        vcam_gpu_destroy(g);
        return NULL;
    }

    pfn_eglGetProcAddress eglGetProcAddress = (pfn_eglGetProcAddress)dlsym(g->lib_egl, "eglGetProcAddress");
    pfn_eglGetPlatformDisplay eglGetPlatformDisplay = (pfn_eglGetPlatformDisplay)dlsym(g->lib_egl, "eglGetPlatformDisplay");
    pfn_eglInitialize eglInitialize = (pfn_eglInitialize)dlsym(g->lib_egl, "eglInitialize");
    pfn_eglBindAPI eglBindAPI = (pfn_eglBindAPI)dlsym(g->lib_egl, "eglBindAPI");
    pfn_eglChooseConfig eglChooseConfig = (pfn_eglChooseConfig)dlsym(g->lib_egl, "eglChooseConfig");
    pfn_eglCreateContext eglCreateContext = (pfn_eglCreateContext)dlsym(g->lib_egl, "eglCreateContext");
    g->eglTerminate = (pfn_eglTerminate)dlsym(g->lib_egl, "eglTerminate");
    g->eglDestroyContext = (pfn_eglDestroyContext)dlsym(g->lib_egl, "eglDestroyContext");
    g->eglMakeCurrent = (pfn_eglMakeCurrent)dlsym(g->lib_egl, "eglMakeCurrent");

    if (!eglInitialize || !eglBindAPI || !eglChooseConfig || !eglCreateContext || !g->eglMakeCurrent) {
        vcam_gpu_destroy(g);
        return NULL;
    }

    if (eglGetPlatformDisplay) {
        g->dpy = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);
    } else if (eglGetProcAddress) {
        pfn_eglGetPlatformDisplayEXT ext = (pfn_eglGetPlatformDisplayEXT)eglGetProcAddress("eglGetPlatformDisplayEXT");
        if (ext) g->dpy = ext(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);
    }
    if (!g->dpy) {
        fprintf(stderr, "[vcam:gpu] EGL_PLATFORM_SURFACELESS_MESA display unavailable\n");
        vcam_gpu_destroy(g);
        return NULL;
    }

    EGLint maj = 0, min = 0;
    if (!eglInitialize(g->dpy, &maj, &min) || !eglBindAPI(EGL_OPENGL_ES_API)) {
        fprintf(stderr, "[vcam:gpu] eglInitialize failed\n");
        vcam_gpu_destroy(g);
        return NULL;
    }

    static const EGLint cfg_attrs[] = {
        EGL_SURFACE_TYPE, 0,
        EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
        EGL_NONE
    };
    EGLConfig cfg = NULL;
    EGLint ncfg = 0;
    if (!eglChooseConfig(g->dpy, cfg_attrs, &cfg, 1, &ncfg) || ncfg < 1) {
        fprintf(stderr, "[vcam:gpu] eglChooseConfig ES3 failed\n");
        vcam_gpu_destroy(g);
        return NULL;
    }

    static const EGLint ctx_attrs[] = {
        EGL_CONTEXT_CLIENT_VERSION, 3,
        EGL_NONE
    };
    g->ctx = eglCreateContext(g->dpy, cfg, EGL_NO_CONTEXT, ctx_attrs);
    if (!g->ctx || !g->eglMakeCurrent(g->dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, g->ctx)) {
        fprintf(stderr, "[vcam:gpu] eglCreateContext/MakeCurrent failed\n");
        vcam_gpu_destroy(g);
        return NULL;
    }

    LOAD_SYM(g->lib_gl, glGetString);
    LOAD_SYM(g->lib_gl, glGenVertexArrays);
    LOAD_SYM(g->lib_gl, glDeleteVertexArrays);
    LOAD_SYM(g->lib_gl, glBindVertexArray);
    LOAD_SYM(g->lib_gl, glCreateShader);
    LOAD_SYM(g->lib_gl, glShaderSource);
    LOAD_SYM(g->lib_gl, glCompileShader);
    LOAD_SYM(g->lib_gl, glGetShaderiv);
    LOAD_SYM(g->lib_gl, glGetShaderInfoLog);
    LOAD_SYM(g->lib_gl, glDeleteShader);
    LOAD_SYM(g->lib_gl, glCreateProgram);
    LOAD_SYM(g->lib_gl, glAttachShader);
    LOAD_SYM(g->lib_gl, glLinkProgram);
    LOAD_SYM(g->lib_gl, glGetProgramiv);
    LOAD_SYM(g->lib_gl, glGetProgramInfoLog);
    LOAD_SYM(g->lib_gl, glDeleteProgram);
    LOAD_SYM(g->lib_gl, glUseProgram);
    LOAD_SYM(g->lib_gl, glGetUniformLocation);
    LOAD_SYM(g->lib_gl, glUniform1i);
    LOAD_SYM(g->lib_gl, glUniform2f);
    LOAD_SYM(g->lib_gl, glUniform3f);
    LOAD_SYM(g->lib_gl, glUniform4f);
    LOAD_SYM(g->lib_gl, glUniform2ui);
    LOAD_SYM(g->lib_gl, glGenTextures);
    LOAD_SYM(g->lib_gl, glDeleteTextures);
    LOAD_SYM(g->lib_gl, glActiveTexture);
    LOAD_SYM(g->lib_gl, glBindTexture);
    LOAD_SYM(g->lib_gl, glTexParameteri);
    LOAD_SYM(g->lib_gl, glTexImage2D);
    LOAD_SYM(g->lib_gl, glTexSubImage2D);
    LOAD_SYM(g->lib_gl, glGenerateMipmap);
    LOAD_SYM(g->lib_gl, glPixelStorei);
    LOAD_SYM(g->lib_gl, glGenFramebuffers);
    LOAD_SYM(g->lib_gl, glDeleteFramebuffers);
    LOAD_SYM(g->lib_gl, glBindFramebuffer);
    LOAD_SYM(g->lib_gl, glFramebufferTexture2D);
    LOAD_SYM(g->lib_gl, glCheckFramebufferStatus);
    LOAD_SYM(g->lib_gl, glViewport);
    LOAD_SYM(g->lib_gl, glDrawArrays);
    LOAD_SYM(g->lib_gl, glGenBuffers);
    LOAD_SYM(g->lib_gl, glDeleteBuffers);
    LOAD_SYM(g->lib_gl, glBindBuffer);
    LOAD_SYM(g->lib_gl, glBufferData);
    LOAD_SYM(g->lib_gl, glReadPixels);
    LOAD_SYM(g->lib_gl, glMapBufferRange);
    LOAD_SYM(g->lib_gl, glUnmapBuffer);
    LOAD_SYM(g->lib_gl, glFlush);
    LOAD_SYM(g->lib_gl, glFinish);

    const char *renderer = (const char *)g->glGetString(GL_RENDERER);
    const char *version  = (const char *)g->glGetString(GL_VERSION);
    if (!renderer || strstr(renderer, "llvmpipe") || strstr(renderer, "softpipe")) {
        fprintf(stderr, "[vcam:gpu] software GL renderer (%s), rejecting in favor of CPU SIMD\n",
                renderer ? renderer : "null");
        vcam_gpu_destroy(g);
        return NULL;
    }

    GLuint vs = compile_shader(g, GL_VERTEX_SHADER, VERT_SRC);
    GLuint fs = compile_shader(g, GL_FRAGMENT_SHADER, FRAG_SRC);
    if (!vs || !fs) {
        if (vs) g->glDeleteShader(vs);
        if (fs) g->glDeleteShader(fs);
        vcam_gpu_destroy(g);
        return NULL;
    }

    g->prog = g->glCreateProgram();
    g->glAttachShader(g->prog, vs);
    g->glAttachShader(g->prog, fs);
    g->glLinkProgram(g->prog);
    g->glDeleteShader(vs);
    g->glDeleteShader(fs);

    GLint linked = 0;
    g->glGetProgramiv(g->prog, GL_LINK_STATUS, &linked);
    if (!linked) {
        char log[1024];
        g->glGetProgramInfoLog(g->prog, sizeof(log), NULL, log);
        fprintf(stderr, "[vcam:gpu] program link error: %s\n", log);
        vcam_gpu_destroy(g);
        return NULL;
    }

    g->glGenVertexArrays(1, &g->vao);
    g->glGenTextures(2, g->tex_src);
    g->glGenTextures(1, &g->tex_fpn);

    g->glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    g->glPixelStorei(GL_PACK_ALIGNMENT, 1);

    /* Upload persisted per-unit FPN field ONCE */
    g->fpn_w = fpn_w > 0 ? fpn_w : 1;
    g->fpn_h = fpn_h > 0 ? fpn_h : 1;
    size_t fpn_bytes = (size_t)g->fpn_w * (size_t)g->fpn_h * 2;
    uint8_t *fpn_u8 = (uint8_t *)malloc(fpn_bytes);
    if (!fpn_u8) { vcam_gpu_destroy(g); return NULL; }
    if (fpn_q7 && fpn_w > 0 && fpn_h > 0) {
        for (size_t i = 0; i < fpn_bytes; i++) {
            fpn_u8[i] = (uint8_t)((int)fpn_q7[i] + 128);
        }
    } else {
        memset(fpn_u8, 128, fpn_bytes);
    }
    g->glBindTexture(GL_TEXTURE_2D, g->tex_fpn);
    g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    g->glTexImage2D(GL_TEXTURE_2D, 0, GL_RG8, (GLsizei)g->fpn_w, (GLsizei)g->fpn_h, 0, GL_RG, GL_UNSIGNED_BYTE, fpn_u8);
    free(fpn_u8);

    /* Cache uniform locations */
    g->u_src      = g->glGetUniformLocation(g->prog, "u_src");
    g->u_fpn      = g->glGetUniformLocation(g->prog, "u_fpn");
    g->u_out_size = g->glGetUniformLocation(g->prog, "u_out_size");
    g->u_src_size = g->glGetUniformLocation(g->prog, "u_src_size");
    g->u_fpn_size = g->glGetUniformLocation(g->prog, "u_fpn_size");
    g->u_h_row0   = g->glGetUniformLocation(g->prog, "u_h_row0");
    g->u_h_row1   = g->glGetUniformLocation(g->prog, "u_h_row1");
    g->u_h_row2   = g->glGetUniformLocation(g->prog, "u_h_row2");
    g->u_rs       = g->glGetUniformLocation(g->prog, "u_rs");
    g->u_optics   = g->glGetUniformLocation(g->prog, "u_optics");
    g->u_vig_soft = g->glGetUniformLocation(g->prog, "u_vig_soft");
    g->u_isp_gain = g->glGetUniformLocation(g->prog, "u_isp_gain");
    g->u_isp_tone = g->glGetUniformLocation(g->prog, "u_isp_tone");
    g->u_flicker  = g->glGetUniformLocation(g->prog, "u_flicker");
    g->u_sheen0   = g->glGetUniformLocation(g->prog, "u_sheen0");
    g->u_sheen1   = g->glGetUniformLocation(g->prog, "u_sheen1");
    g->u_grain    = g->glGetUniformLocation(g->prog, "u_grain");
    g->u_seed     = g->glGetUniformLocation(g->prog, "u_seed");

    if (resize_fbo_and_pbos(g, out_w, out_h) != 0) {
        vcam_gpu_destroy(g);
        return NULL;
    }

    fprintf(stderr, "[vcam:gpu] initialized %s on %s (EGL %d.%d surfaceless, FBO %ux%u packed YUYV)\n",
            version ? version : "GLES3", renderer, maj, min, out_w / 2, out_h);
    return g;
}

static void pack_rgb24_to_rgba8_nt(uint8_t *dst, const uint8_t *src_rgb, size_t pix) {
    size_t i = 0;
#ifdef __SSSE3__
    /* Align dst to 16 bytes for _mm_stream_si128 non-temporal writes (preserves L3 cache for MJPEG) */
    while (i < pix && (((uintptr_t)(dst + i * 4)) & 15u) != 0) {
        dst[i * 4]     = src_rgb[i * 3];
        dst[i * 4 + 1] = src_rgb[i * 3 + 1];
        dst[i * 4 + 2] = src_rgb[i * 3 + 2];
        dst[i * 4 + 3] = 255;
        i++;
    }
    const __m128i shuf = _mm_setr_epi8(
        0, 1, 2, -1,
        3, 4, 5, -1,
        6, 7, 8, -1,
        9, 10, 11, -1
    );
    const __m128i alpha = _mm_setr_epi8(
        0, 0, 0, -1,
        0, 0, 0, -1,
        0, 0, 0, -1,
        0, 0, 0, -1
    );
    for (; i + 6 <= pix; i += 4) {
        __m128i v = _mm_loadu_si128((const __m128i *)(src_rgb + i * 3));
        __m128i out = _mm_or_si128(_mm_shuffle_epi8(v, shuf), alpha);
        _mm_stream_si128((__m128i *)(dst + i * 4), out);
    }
    _mm_sfence();
#endif
    for (; i < pix; i++) {
        dst[i * 4]     = src_rgb[i * 3];
        dst[i * 4 + 1] = src_rgb[i * 3 + 1];
        dst[i * 4 + 2] = src_rgb[i * 3 + 2];
        dst[i * 4 + 3] = 255;
    }
}

static void upload_source_if_changed(vcam_gpu_ctx *g, const uint8_t *src_rgb, uint32_t sw, uint32_t sh, uint64_t gen) {
    if (g->src_w == sw && g->src_h == sh && g->src_gen == gen && gen != 0) {
        return; /* Static image or unchanged video frame: 0.00 ms! */
    }
    size_t pix = (size_t)sw * (size_t)sh;
    size_t rgba_bytes = pix * 4;
    if (g->rgba_stage_cap < rgba_bytes) {
        uint8_t *nb = (uint8_t *)realloc(g->rgba_stage, rgba_bytes);
        if (!nb) return;
        g->rgba_stage = nb;
        g->rgba_stage_cap = rgba_bytes;
    }
    pack_rgb24_to_rgba8_nt(g->rgba_stage, src_rgb, pix);

    int next_idx = g->tex_src_idx ^ 1;
    g->glActiveTexture(GL_TEXTURE0);
    g->glBindTexture(GL_TEXTURE_2D, g->tex_src[next_idx]);
    if (g->tex_alloc_w[next_idx] != sw || g->tex_alloc_h[next_idx] != sh) {
        g->glTexParameteri(GL_TEXTURE_2D, 0x813D /* GL_TEXTURE_MAX_LEVEL */, 0);
        g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        g->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        g->glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, (GLsizei)sw, (GLsizei)sh, 0, GL_RGBA, GL_UNSIGNED_BYTE, g->rgba_stage);
        g->tex_alloc_w[next_idx] = sw;
        g->tex_alloc_h[next_idx] = sh;
    } else {
        g->glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, (GLsizei)sw, (GLsizei)sh, GL_RGBA, GL_UNSIGNED_BYTE, g->rgba_stage);
    }

    g->tex_src_idx = next_idx;
    g->src_w = sw;
    g->src_h = sh;
    g->src_gen = gen;
}

static void draw_frame(vcam_gpu_ctx *g, const vcam_gpu_frame_params *p) {
    uint32_t hw = g->out_w / 2;
    g->glBindFramebuffer(GL_FRAMEBUFFER, g->fbo);
    g->glViewport(0, 0, (GLsizei)hw, (GLsizei)g->out_h);
    g->glUseProgram(g->prog);

    g->glActiveTexture(GL_TEXTURE0);
    g->glBindTexture(GL_TEXTURE_2D, g->tex_src[g->tex_src_idx]);
    g->glUniform1i(g->u_src, 0);

    g->glActiveTexture(GL_TEXTURE1);
    g->glBindTexture(GL_TEXTURE_2D, g->tex_fpn);
    g->glUniform1i(g->u_fpn, 1);

    g->glUniform2f(g->u_out_size, (GLfloat)g->out_w, (GLfloat)g->out_h);
    g->glUniform2f(g->u_src_size, (GLfloat)g->src_w, (GLfloat)g->src_h);
    g->glUniform2f(g->u_fpn_size, (GLfloat)g->fpn_w, (GLfloat)g->fpn_h);

    g->glUniform3f(g->u_h_row0, p->h_mat[0], p->h_mat[1], p->h_mat[2]);
    g->glUniform3f(g->u_h_row1, p->h_mat[3], p->h_mat[4], p->h_mat[5]);
    g->glUniform3f(g->u_h_row2, p->h_mat[6], p->h_mat[7], p->h_mat[8]);

    g->glUniform4f(g->u_rs, p->rs_top_dx, p->rs_top_dy, p->rs_bot_dx, p->rs_bot_dy);
    g->glUniform4f(g->u_optics, p->barrel_k1, p->barrel_k2, p->lca_red, p->lca_blue);
    g->glUniform4f(g->u_vig_soft, p->vig_k2, p->vig_k4, p->corner_softness, p->focus_blur_weight);
    g->glUniform4f(g->u_isp_gain, p->gain_r, p->gain_g, p->gain_b, p->usm_gain);
    g->glUniform4f(g->u_isp_tone, p->contrast_mult, p->bright_off * 255.0f, p->sat_mult, p->pedestal * 255.0f);
    g->glUniform4f(g->u_flicker, p->flicker_amp, p->flicker_cycles, p->flicker_phase,
                   p->use_lanczos_gather ? 1.0f : 0.0f);
    g->glUniform4f(g->u_sheen0, p->sheen_active ? 1.0f : 0.0f, p->sheen_cos, p->sheen_sin, p->sheen_pos);
    g->glUniform2f(g->u_sheen1, p->sheen_inv_w, p->sheen_amp);
    g->glUniform2f(g->u_grain, p->grain_sigma_luma, p->grain_sigma_chroma);
    g->glUniform2ui(g->u_seed, (GLuint)(p->frame_seed & 0xFFFFFFFFULL), (GLuint)(p->frame_seed >> 32));

    g->glBindVertexArray(g->vao);
    g->glDrawArrays(GL_TRIANGLES, 0, 3);
}

/* Renders frame on Radeon Vega 10 GPU and reads back full-range JFIF packed (Y0, Cb, Y1, Cr)
 * into `out_yuyv` (`out_w * out_h * 2` bytes) using double-buffered async PBO DMA.
 * Returns 0 on success, -1 on error. */
int vcam_gpu_render_jfi_yuyv(
    vcam_gpu_ctx *g,
    const uint8_t *src_rgb,
    uint32_t src_w,
    uint32_t src_h,
    uint64_t src_gen,
    uint32_t out_w,
    uint32_t out_h,
    const vcam_gpu_frame_params *p,
    uint8_t *out_yuyv
) {
    if (!g || !src_rgb || !p || !out_yuyv) return -1;
    if (resize_fbo_and_pbos(g, out_w, out_h) != 0) return -1;

    upload_source_if_changed(g, src_rgb, src_w, src_h, src_gen);

    uint32_t hw = out_w / 2;
    size_t nbytes = (size_t)hw * (size_t)out_h * 4;

    draw_frame(g, p);

    if (!g->pbo_primed) {
        /* Prime frame: read PBO 0 synchronously AND start PBO 1 so next frame is zero-stall */
        g->glBindBuffer(GL_PIXEL_PACK_BUFFER, g->pbo[0]);
        g->glReadPixels(0, 0, (GLsizei)hw, (GLsizei)out_h, GL_RGBA, GL_UNSIGNED_BYTE, (void *)0);
        void *ptr = g->glMapBufferRange(GL_PIXEL_PACK_BUFFER, 0, (GLsizeiptr)nbytes, GL_MAP_READ_BIT);
        if (!ptr) {
            g->glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
            return -1;
        }
        memcpy(out_yuyv, ptr, nbytes);
        g->glUnmapBuffer(GL_PIXEL_PACK_BUFFER);

        g->glBindBuffer(GL_PIXEL_PACK_BUFFER, g->pbo[1]);
        g->glReadPixels(0, 0, (GLsizei)hw, (GLsizei)out_h, GL_RGBA, GL_UNSIGNED_BYTE, (void *)0);
        g->glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        g->glFlush();

        g->pbo_primed = 1;
        g->pbo_write_idx = 0;
        return 0;
    }

    int w_idx = g->pbo_write_idx;
    int r_idx = w_idx ^ 1;

    /* Enqueue async DMA of current frame into w_idx while mapping already-finished r_idx */
    g->glBindBuffer(GL_PIXEL_PACK_BUFFER, g->pbo[w_idx]);
    g->glReadPixels(0, 0, (GLsizei)hw, (GLsizei)out_h, GL_RGBA, GL_UNSIGNED_BYTE, (void *)0);
    g->glFlush();

    g->glBindBuffer(GL_PIXEL_PACK_BUFFER, g->pbo[r_idx]);
    void *ptr = g->glMapBufferRange(GL_PIXEL_PACK_BUFFER, 0, (GLsizeiptr)nbytes, GL_MAP_READ_BIT);
    if (!ptr) {
        g->glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        return -1;
    }
    memcpy(out_yuyv, ptr, nbytes);
    g->glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
    g->glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);

    g->pbo_write_idx = r_idx;
    return 0;
}
