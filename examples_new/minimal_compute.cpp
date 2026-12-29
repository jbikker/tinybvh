// TinyBVH with an OpenGL compute shader: build a BVH over random triangles on the CPU, send it and a batch of rays to
// the GPU, trace the rays in a compute shader, read the hits back and check them against the CPU. The scene and the rays
// are those of minimal_gpu.cpp, which does the same with OpenCL. The shader is a plain, unoptimized walk of TinyBVH's
// standard 2-wide BVH: the point is the flow of data to and from the GPU. Windows and Linux only; no window opens.
// The OpenGL functions are loaded by hand, so nothing beyond the system's OpenGL is needed. Build using:
// Windows: cl /O2 /EHsc /std:c++17 /I. /I.. minimal_compute.cpp opengl32.lib user32.lib gdi32.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_compute.cpp -o minimal_compute -lEGL -lGL

#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <cmath> // fabsf
#include <cstddef> // ptrdiff_t
#include <cstdio> // printf
#include <cstdlib> // rand, RAND_MAX
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <EGL/egl.h>
#endif
#include <GL/gl.h> // OpenGL 1.1 only: the rest is loaded by hand, at the end of this file
#ifndef APIENTRY
#define APIENTRY
#endif

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The scene: 3 vertices per triangle, each a bvhvec4: x, y, z and a free float. Builds need this 16-byte stride.
#define TRIANGLE_COUNT 8192
static bvhvec4 vertices[TRIANGLE_COUNT * 3];
#define RAY_COUNT 64

// The compute shader: one thread walks the BVH for one ray and writes the nearest hit (t, u, v, triangle) into it.
// A BVH node is 32 bytes: its box minimum and leftFirst, then its box maximum and triCount. An inner node's children
// are nodes leftFirst and leftFirst + 1; a leaf holds triangles primIdx[leftFirst] .. primIdx[leftFirst + triCount - 1].
static const char* shaderSource = R"glsl(
#version 430
layout( local_size_x = 64 ) in;
struct Ray { vec4 O, D, rD, hit; };
layout( std430, binding = 0 ) readonly buffer Nodes { vec4 nodes[]; }; // 2 per node
layout( std430, binding = 1 ) readonly buffer Indices { uint primIdx[]; };
layout( std430, binding = 2 ) readonly buffer Vertices { vec4 verts[]; }; // 3 per triangle
layout( std430, binding = 3 ) buffer Rays { Ray rays[]; };
void main()
{
	const uint i = gl_GlobalInvocationID.x;
	if (i >= rays.length()) return;
	const vec3 O = rays[i].O.xyz, D = rays[i].D.xyz, rD = rays[i].rD.xyz;
	vec4 hit = rays[i].hit; // t, u, v, triangle; t starts at 1e30
	uint stack[64], stackPtr = 1;
	stack[0] = 0; // the root
	while (stackPtr > 0)
	{
		const uint node = stack[--stackPtr];
		const vec4 lo = nodes[node * 2], hi = nodes[node * 2 + 1];
		const vec3 t1 = (lo.xyz - O) * rD, t2 = (hi.xyz - O) * rD, tn = min( t1, t2 ), tf = max( t1, t2 );
		if (max( max( tn.x, tn.y ), max( tn.z, 0.0 ) ) > min( min( tf.x, tf.y ), min( tf.z, hit.x ) )) continue; // missed
		const uint leftFirst = floatBitsToUint( lo.w ), triCount = floatBitsToUint( hi.w );
		if (triCount == 0) { stack[stackPtr++] = leftFirst, stack[stackPtr++] = leftFirst + 1; continue; }
		for (uint k = leftFirst; k < leftFirst + triCount; k++) // Moeller-Trumbore, as in minimal_gpu.cpp
		{
			const uint tri = primIdx[k];
			const vec3 v0 = verts[tri * 3].xyz, e1 = verts[tri * 3 + 1].xyz - v0, e2 = verts[tri * 3 + 2].xyz - v0;
			const vec3 h = cross( D, e2 ), s = O - v0, q = cross( s, e1 );
			const float f = 1 / dot( e1, h ), u = f * dot( s, h ), v = f * dot( D, q ), t = f * dot( e2, q );
			if (u >= 0 && v >= 0 && u + v <= 1 && t > 0 && t < hit.x) hit = vec4( t, u, v, uintBitsToFloat( tri ) );
		}
	}
	rays[i].hit = hit;
}
)glsl";

// A ray as the shader sees it (struct Ray above): origin, direction, reciprocal direction, hit (t, u, v, triangle).
struct GPURay { bvhvec4 O, D, rD, hit; };

// The OpenGL plumbing, at the end of this file: the functions beyond OpenGL 1.1, each named once in this list, and
// three helpers.
#define GL_FUNCTIONS( F ) \
	F( GLuint, glCreateShader, GLenum ) \
	F( void, glShaderSource, GLuint, GLsizei, const char* const*, const GLint* ) \
	F( void, glCompileShader, GLuint ) \
	F( void, glGetShaderInfoLog, GLuint, GLsizei, GLsizei*, char* ) \
	F( GLuint, glCreateProgram, void ) \
	F( void, glAttachShader, GLuint, GLuint ) \
	F( void, glLinkProgram, GLuint ) \
	F( void, glGetProgramiv, GLuint, GLenum, GLint* ) \
	F( void, glGetProgramInfoLog, GLuint, GLsizei, GLsizei*, char* ) \
	F( void, glUseProgram, GLuint ) \
	F( void, glGenBuffers, GLsizei, GLuint* ) \
	F( void, glBindBuffer, GLenum, GLuint ) \
	F( void, glBufferData, GLenum, ptrdiff_t, const void*, GLenum ) \
	F( void, glBindBufferBase, GLenum, GLuint, GLuint ) \
	F( void, glGetBufferSubData, GLenum, ptrdiff_t, ptrdiff_t, void* ) \
	F( void, glDispatchCompute, GLuint, GLuint, GLuint ) \
	F( void, glMemoryBarrier, GLbitfield )
#define DECLARE_GL( type, name, ... ) static type( APIENTRY* name )( __VA_ARGS__ );
GL_FUNCTIONS( DECLARE_GL )
enum : GLenum // the OpenGL 4.3 constants used here, under local names
{
	COMPUTE_SHADER = 0x91B9, SHADER_STORAGE_BUFFER = 0x90D2, LINK_STATUS = 0x8B82, DYNAMIC_COPY = 0x88EA,
	BUFFER_UPDATE_BARRIER_BIT = 0x0200
};
static bool InitGL(); // make a context current and load the functions above
static GLuint BuildProgram( const char* source ); // compile and link a compute shader; 0 on an error, after the log
static GLuint Upload( GLuint binding, const void* data, size_t bytes ); // a storage buffer at a shader binding

// Helpers: a random float in 0..1 and a random vector in the unit cube.
static float R() { return rand() / (float)RAND_MAX; }
static bvhvec3 R3() { return bvhvec3( R(), R(), R() ); }

int main()
{
	// 1. The scene and the BVH, on the CPU: small random triangles, each in a 0.1 cube at a random position.
	for (uint32_t i = 0; i < TRIANGLE_COUNT; i++)
	{
		bvhvec3 position = R3();
		for (int v = 0; v < 3; v++) vertices[i * 3 + v] = bvhvec4( position + 0.1f * R3(), 0 );
	}
	BVH bvh;
	bvh.Build( vertices, TRIANGLE_COUNT );
	// 2. The rays, as in minimal_gpu.cpp: from in front of the cube, fanning out vertically. The CPU keeps them, to
	// check the GPU's hits later; the GPU gets a copy in its own layout, with no hit yet (t = 1e30).
	static Ray rays[RAY_COUNT];
	static GPURay gpuRays[RAY_COUNT];
	for (int i = 0; i < RAY_COUNT; i++)
	{
		rays[i] = Ray( bvhvec3( 0.5f, 0.5f, -1 ), bvhvec3( 0.1f, R() - 0.5f, 2 ) );
		gpuRays[i] = { bvhvec4( rays[i].O, 0 ), bvhvec4( rays[i].D, 0 ), bvhvec4( rays[i].rD, 0 ), bvhvec4( BVH_FAR, 0, 0, 0 ) };
	}
	// 3. OpenGL and the shader.
	if (!InitGL()) return 1;
	const GLuint program = BuildProgram( shaderSource );
	if (!program) return 1;
	printf( "OpenGL %s on %s\n", (const char*)glGetString( GL_VERSION ), (const char*)glGetString( GL_RENDERER ) );
	// 4. The data to the GPU, one storage buffer per binding of the shader.
	Upload( 0, bvh.bvhNode, bvh.usedNodes * sizeof( BVH::BVHNode ) ); // nodes
	Upload( 1, bvh.primIdx, bvh.idxCount * sizeof( uint32_t ) ); // triangle indices
	Upload( 2, vertices, sizeof( vertices ) ); // vertices
	const GLuint rayBuffer = Upload( 3, gpuRays, sizeof( gpuRays ) ); // rays
	// 5. Run one thread per ray, in groups of 64. The barrier makes the shader's writes visible to the read-back.
	glUseProgram( program );
	glDispatchCompute( (RAY_COUNT + 63) / 64, 1, 1 );
	glMemoryBarrier( BUFFER_UPDATE_BARRIER_BIT );
	// 6. The rays back from the GPU; compare each hit with the CPU's, for the same ray.
	glBindBuffer( SHADER_STORAGE_BUFFER, rayBuffer );
	glGetBufferSubData( SHADER_STORAGE_BUFFER, 0, sizeof( gpuRays ), gpuRays );
	int same = 0;
	for (int i = 0; i < RAY_COUNT; i++)
	{
		const float t = gpuRays[i].hit.x; // BVH_FAR: no hit
		const uint32_t prim = tinybvh_as_uint( gpuRays[i].hit.w );
		bvh.Intersect( rays[i] );
		const Intersection& cpu = rays[i].hit;
		const bool bothMiss = t == BVH_FAR && cpu.t == BVH_FAR;
		const bool sameHit = prim == cpu.prim && fabsf( t - cpu.t ) < 1e-4f * cpu.t;
		if (bothMiss || sameHit) same++; else printf( "ray %i: GPU t = %f, CPU t = %f\n", i, t, cpu.t );
		if (i < 4) printf( "ray %i: %s triangle %u at t = %f\n", i, t < BVH_FAR ? "hit" : "missed", prim, t );
	}
	printf( "%i of %i rays have the same hit on the CPU\n", same, RAY_COUNT );
	return same == RAY_COUNT ? 0 : 1;
}

// ------------------------------------------------------------------------------------------------------------------
// The OpenGL plumbing: a context without a visible window, the functions, the program and the buffers.

// Make an OpenGL context current: a hidden window on Windows, no surface at all on Linux. Then load the functions
// by name: the system's OpenGL library exports only OpenGL 1.1.
static bool InitGL()
{
#ifdef _WIN32
	HWND window = CreateWindowA( "STATIC", "", 0, 0, 0, 1, 1, 0, 0, 0, 0 ); // never shown
	HDC dc = GetDC( window );
	PIXELFORMATDESCRIPTOR format = {};
	format.nSize = sizeof( format ), format.nVersion = 1, format.dwFlags = PFD_SUPPORT_OPENGL | PFD_DRAW_TO_WINDOW;
	format.iPixelType = PFD_TYPE_RGBA, format.cColorBits = 32;
	HGLRC context = SetPixelFormat( dc, ChoosePixelFormat( dc, &format ), &format ) ? wglCreateContext( dc ) : 0;
	if (!context || !wglMakeCurrent( dc, context )) return printf( "no OpenGL context\n" ), false;
	// The driver's newest compatibility profile: OpenGL 4.6 on current GPUs.
#define LOAD_GL( type, name, ... ) name = (type( APIENTRY* )( __VA_ARGS__ ))(void*)wglGetProcAddress( #name );
#else
	// The surfaceless platform needs no X server; without it, the default display. Each failing step says so.
	EGLDisplay display = eglGetPlatformDisplay( 0x31DD /* EGL_PLATFORM_SURFACELESS_MESA */, EGL_DEFAULT_DISPLAY, 0 );
	if (display == EGL_NO_DISPLAY || !eglInitialize( display, 0, 0 ))
		if ((display = eglGetDisplay( EGL_DEFAULT_DISPLAY )) == EGL_NO_DISPLAY || !eglInitialize( display, 0, 0 ))
			return printf( "EGL: no display (error 0x%x)\n", eglGetError() ), false;
	// A config for OpenGL. Without a window there are only pbuffer configs; eglChooseConfig asks for window ones by default.
	const EGLint configAttributes[] = { EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE };
	const EGLint contextAttributes[] = { EGL_CONTEXT_MAJOR_VERSION, 4, EGL_CONTEXT_MINOR_VERSION, 3, EGL_NONE };
	EGLConfig config;
	EGLint configs = 0;
	if (!eglBindAPI( EGL_OPENGL_API )) return printf( "EGL: no OpenGL API (error 0x%x)\n", eglGetError() ), false;
	if (!eglChooseConfig( display, configAttributes, &config, 1, &configs ) || !configs)
		return printf( "EGL: no OpenGL config (error 0x%x)\n", eglGetError() ), false;
	EGLContext context = eglCreateContext( display, config, EGL_NO_CONTEXT, contextAttributes );
	if (context == EGL_NO_CONTEXT) return printf( "EGL: no OpenGL 4.3 context (error 0x%x)\n", eglGetError() ), false;
	if (!eglMakeCurrent( display, EGL_NO_SURFACE, EGL_NO_SURFACE, context )) // needs EGL_KHR_surfaceless_context
		return printf( "EGL: context not current without a surface (error 0x%x)\n", eglGetError() ), false;
#define LOAD_GL( type, name, ... ) name = (type( APIENTRY* )( __VA_ARGS__ ))(void*)eglGetProcAddress( #name );
#endif
	GL_FUNCTIONS( LOAD_GL )
#define CHECK_GL( type, name, ... ) if (!name) return printf( #name ": not found (OpenGL 4.3 needed)\n" ), false;
	GL_FUNCTIONS( CHECK_GL )
	return true;
}

// Compile and link a compute shader. If it does not link, print the compiler's and the linker's logs and return 0.
static GLuint BuildProgram( const char* source )
{
	const GLuint shader = glCreateShader( COMPUTE_SHADER ), program = glCreateProgram();
	glShaderSource( shader, 1, &source, 0 );
	glCompileShader( shader );
	glAttachShader( program, shader );
	glLinkProgram( program );
	GLint linked = 0;
	glGetProgramiv( program, LINK_STATUS, &linked );
	if (linked) return program;
	static char log[16384];
	glGetShaderInfoLog( shader, sizeof( log ), 0, log ), printf( "%s\n", log );
	glGetProgramInfoLog( program, sizeof( log ), 0, log ), printf( "%s\n", log );
	return 0;
}

// Copy data to a new storage buffer and attach it to a binding of the shader (layout( binding = .. )).
static GLuint Upload( GLuint binding, const void* data, size_t bytes )
{
	GLuint buffer;
	glGenBuffers( 1, &buffer );
	glBindBuffer( SHADER_STORAGE_BUFFER, buffer );
	glBufferData( SHADER_STORAGE_BUFFER, (ptrdiff_t)bytes, data, DYNAMIC_COPY ); // one usage hint for every buffer
	glBindBufferBase( SHADER_STORAGE_BUFFER, binding, buffer );
	return buffer;
}
