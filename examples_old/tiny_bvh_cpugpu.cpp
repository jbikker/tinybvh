// This example keeps the CPU and the GPU busy at the same time. The GPU traces batches of rays
// (GPUTracer, tiny_bvh_ocl.h); all CPU threads but one shade the hits and write the next rays.
// The screen is split in parts, one GPUTracer slot each. Press O to switch between:
// - serial: trace a part, wait, shade it; CPU and GPU take turns;
// - overlapped: shade one part while the GPU traces the other.
// The bars at the bottom show how busy each side is: CPU threads (orange), copies to and from the
// GPU (blue), the GPU's trace kernel (green). Keys + and - add synthetic shading work per hit.
// Build with MODE set to CPU_ONLY to trace on the CPU as well (no GPU needed), or to GPU_ONLY to trace and
// shade in one GPU kernel, to compare the three.
// Scene: "Crater City - Terrain" by artfromheath, CC-BY-4.0 (testdata/cratercity/license.txt), the Stanford
// bunny, and 50 reflective balls, rolled downhill at startup until they rest.
//
// Usage: tiny_bvh_cpugpu [gpu <vendor>] [parts <1-3>] [work <fmas per hit>] [threads <n>] [bench <frames> [image.ppm]]
// bench: no viewer; frame times serial against overlapped, and a check that both give the same image.

#define CPU_ONLY 0 // the CPU traces and shades, on all hardware threads
#define HYBRID 1   // the GPU traces, the CPU shades
#define GPU_ONLY 2 // one kernel traces and shades (kernels/cpugpu.cl); the CPU only shows the image
#ifndef MODE
#define MODE HYBRID
#endif

#define FENSTER_APP_IMPLEMENTATION
#define SCRWIDTH 1280
#define SCRHEIGHT 720
#include "external/fenster.h" // https://github.com/zserge/fenster

#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#define TINY_OCL_IMPLEMENTATION
#include "tiny_ocl.h"
#define TINYBVH_OCL_TIMING // GPUTracer::Timing: device times per batch, for the bars
#include "tiny_bvh_ocl.h"
using namespace tinybvh;

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <fstream>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#ifdef _MSC_VER
#pragma warning( push )
#pragma warning( disable: 4100 ) // unreferenced parameter, inside stb_image at /W4
#endif
#include "external/stb_image.h" // https://github.com/nothings/stb
#ifdef _MSC_VER
#pragma warning( pop )
#endif

constexpr uint32_t W = SCRWIDTH, H = SCRHEIGHT, PIXELS = W * H;
constexpr uint32_t MAXDEPTH = 4; // a primary ray and 3 bounces
static uint32_t parts = 2;       // batches in flight
static uint32_t work = 0;        // synthetic shading work: dependent FMAs per hit
static bool overlap = true;
static float exposure = 1.5f;

static double Now() { return std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now().time_since_epoch() ).count(); }

// A thread pool: Run( n, fn ) calls fn( first, count ) on chunks of 0..n-1 until none are left, and
// records how long each thread was busy.
struct Pool
{
	static constexpr uint32_t CHUNK = 256;
	explicit Pool( const uint32_t n ) : busy( n, 0.0 )
	{
		for (uint32_t t = 0; t < n; t++) threads.emplace_back( [this, t] { Loop( t ); } );
	}
	~Pool()
	{
		{ std::lock_guard<std::mutex> l( m ); quit = true; }
		go.notify_all();
		for (auto& t : threads) t.join();
	}
	void Run( const uint32_t n, const std::function<void( uint32_t, uint32_t )>& fn )
	{
		{ std::lock_guard<std::mutex> l( m ); job = &fn, items = n, next = 0, running = (uint32_t)threads.size(), generation++; }
		go.notify_all();
		std::unique_lock<std::mutex> l( m );
		done.wait( l, [this] { return running == 0; } );
	}
	void Loop( const uint32_t t )
	{
		for (uint64_t seen = 0;;)
		{
			{
				std::unique_lock<std::mutex> l( m );
				go.wait( l, [&] { return quit || generation != seen; } );
				if (quit) return;
				seen = generation;
			}
			const double t0 = Now();
			for (uint32_t i; (i = next.fetch_add( CHUNK )) < items;) (*job)( i, tinybvh_min( CHUNK, items - i ) );
			busy[t] += Now() - t0;
			std::lock_guard<std::mutex> l( m );
			if (--running == 0) done.notify_one();
		}
	}
	std::vector<std::thread> threads;
	std::vector<double> busy; // ms per thread, summed
	std::mutex m;
	std::condition_variable go, done;
	const std::function<void( uint32_t, uint32_t )>* job = nullptr;
	std::atomic<uint32_t> next{ 0 };
	uint32_t items = 0, running = 0;
	uint64_t generation = 0;
	bool quit = false;
};
static Pool* pool;

// Scene: triangles, and per triangle a material and three UVs
struct Material { bvhvec3 color; int texture; int ball = -1; };
struct Ball { bvhvec3 c; float r; bool mirror; }; // mirror: pure specular; otherwise half white diffuse, half specular
static std::vector<Ball> balls;
struct Texture { uint32_t width, height, first; };
static std::vector<bvhvec4> tris;
static std::vector<float> uvs; // 6 floats per triangle
static std::vector<uint32_t> triMaterial, texels;
static std::vector<Material> materials;
static std::vector<Texture> textures;
static std::vector<float> sky;
static int skyW = 0, skyH = 0;
static float linear[256]; // sRGB byte to linear
static BVH bvh;
static GPUTracer tracer;
#if MODE == CPU_ONLY
static BVH8_CPU bvh8; // the CPU's fastest layout; same triangles, so the same prim indices
static std::vector<GPURay> cpuRays[3]; // the CPU traces the same rays and hits as the GPU would
static std::vector<GPUHit> cpuHits[3];
static GPURay* Rays( const uint32_t part ) { return cpuRays[part].data(); }
static const GPUHit* Hits( const uint32_t part ) { return cpuHits[part].data(); }
#elif MODE == HYBRID
static GPURay* Rays( const uint32_t part ) { return tracer.Rays( part ); }
static const GPUHit* Hits( const uint32_t part ) { return tracer.Hits( part ); }
#endif
#if MODE == GPU_ONLY
static BVH_GPU gpuBVH; // the layout kernels/traverse.cl walks
static tinyocl::Kernel* render;
static tinyocl::Buffer* gpu[13]; // accum, pixels, nodes, verts, tris, uvs, triMat, mats, matBall, balls, texels, lut, sky
static std::vector<bvhvec4> gpuAccum( PIXELS ), gpuMats, gpuBalls;
static std::vector<int> gpuMatBall;
static std::vector<uint32_t> gpuPixels( PIXELS );
#endif

// Camera
static bvhvec3 eye( -14, 8, 40 ), view = tinybvh_normalize( bvhvec3( 14, -2.5f, -40 ) ), p0, p1, p2;
static void SetView()
{
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ), up = (float)H / W * tinybvh_cross( right, view );
	const bvhvec3 C = eye + 1.2f * view;
	p0 = C - right + up, p1 = C + right + up, p2 = C - right - up;
}

// Paths: one per pixel per frame. The GPURay in a slot at index i belongs to path[part][i].
struct Path { bvhvec3 O; uint32_t pixel; bvhvec3 D; uint32_t seed; bvhvec3 T; uint32_t depth; };
static std::vector<Path> path[3], packed[3]; // packed: the paths that go on, swapped with path after shading
static uint32_t live[3];
static bool inFlight[3];
static std::vector<bvhvec3> accum( PIXELS );
static uint32_t spp = 0;
static std::atomic<uint32_t> sink( 0 ); // keeps the synthetic work from being optimized away

// Per frame: wall time, and busy times for the bars
struct Load { double ms = 0, cpu = 0, copies = 0, kernel = 0, trace = 0; } load; // trace: the CPU's, in CPU_ONLY

// Random numbers, sRGB to linear
static float RandomFloat( uint32_t& s ) { s ^= s << 13, s ^= s >> 17, s ^= s << 5; return (s >> 8) * (1.0f / 16777216.0f); }
static bvhvec3 Linear( const uint32_t c ) { return bvhvec3( linear[(c >> 16) & 255], linear[(c >> 8) & 255], linear[c & 255] ); }

#if MODE != GPU_ONLY // the CPU's half of the path tracer; GPU_ONLY does all of it in kernels/cpugpu.cl
static uint32_t WangHash( uint32_t s ) { s = (s ^ 61) ^ (s >> 16), s *= 9, s = s ^ (s >> 4), s *= 0x27d4eb2d; return s ^ (s >> 15); }
static bvhvec3 CosineDir( const bvhvec3 N, uint32_t& seed )
{
	const float z = 2 * RandomFloat( seed ) - 1, phi = 6.2831853f * RandomFloat( seed ), r = sqrtf( tinybvh_max( 0.0f, 1 - z * z ) );
	return tinybvh_normalize( N + bvhvec3( r * cosf( phi ), r * sinf( phi ), z ) );
}

// Shading inputs
static bvhvec3 Albedo( const uint32_t prim, const float u, const float v )
{
	const Material& m = materials[triMaterial[prim]];
	if (m.texture < 0) return m.color;
	const Texture& t = textures[m.texture];
	const float* q = &uvs[prim * 6], w = 1 - u - v;
	const float tu = w * q[0] + u * q[2] + v * q[4], tv = w * q[1] + u * q[3] + v * q[5];
	const float x = (tu - floorf( tu )) * t.width - 0.5f, y = (1 - (tv - floorf( tv ))) * t.height - 0.5f; // v = 0 at the bottom
	const int x0 = (int)floorf( x ), y0 = (int)floorf( y );
	const float fx = x - x0, fy = y - y0;
	auto T = [&]( int px, int py ) {
		px = (px + t.width) % t.width, py = tinybvh_min( tinybvh_max( py, 0 ), (int)t.height - 1 );
		return Linear( texels[t.first + px + py * t.width] );
	};
	return m.color * ((T( x0, y0 ) * (1 - fx) + T( x0 + 1, y0 ) * fx) * (1 - fy) + (T( x0, y0 + 1 ) * (1 - fx) + T( x0 + 1, y0 + 1 ) * fx) * fy);
}
static bvhvec3 Sky( const bvhvec3 D )
{
	float phi = atan2f( D.z, D.x );
	if (phi < 0) phi += 6.2831853f;
	const int u = tinybvh_min( (int)(skyW * phi * 0.15915494f), skyW - 1 );
	const int v = tinybvh_min( (int)(skyH * acosf( tinybvh_min( tinybvh_max( D.y, -1.0f ), 1.0f ) ) * 0.31830989f), skyH - 1 );
	const float* s = &sky[(u + v * skyW) * 3];
	return bvhvec3( s[0], s[1], s[2] );
}

// Start the paths of one part of the screen: primary rays, straight into the part's slot.
static void Generate( const uint32_t part )
{
	const uint32_t first = PIXELS * part / parts, n = PIXELS * (part + 1) / parts - first;
	GPURay* rays = Rays( part );
	pool->Run( n, [&]( uint32_t i0, uint32_t count ) {
		for (uint32_t i = i0; i < i0 + count; i++)
		{
			const uint32_t pixel = first + i;
			uint32_t seed = WangHash( pixel * 7919 + spp * 104729 + 1 );
			const float u = ((pixel % W) + RandomFloat( seed )) / W, v = ((pixel / W) + RandomFloat( seed )) / H;
			const bvhvec3 D = tinybvh_normalize( p0 + u * (p1 - p0) + v * (p2 - p0) - eye );
			path[part][i] = { eye, pixel, D, seed, bvhvec3( 1 ), 0 };
			rays[i] = { eye, BVH_FAR, D, 0xffff };
		}
	} );
	live[part] = n;
}

// Shade the hits of one part: sky on a miss, otherwise the albedo and a cosine-weighted bounce. The
// paths that go on are packed to the front, and their rays written into the slot for the next batch.
static void Shade( const uint32_t part )
{
	const GPUHit* hits = Hits( part );
	GPURay* rays = Rays( part );
	std::atomic<uint32_t> count( 0 );
	pool->Run( live[part], [&]( uint32_t i0, uint32_t n ) {
		Path out[Pool::CHUNK];
		uint32_t k = 0;
		float burn = 0;
		for (uint32_t i = i0; i < i0 + n; i++)
		{
			Path p = path[part][i];
			const GPUHit& h = hits[i];
			float x = h.t;
			for (uint32_t j = 0; j < work; j++) x = x * 0.999f + 0.0001f; // synthetic load
			burn += x;
			if (h.t >= BVH_FAR) { accum[p.pixel] += p.T * Sky( p.D ); continue; }
			if (const int ball = materials[triMaterial[h.prim]].ball; ball >= 0)
			{
				// the sphere's own normal, not the facet's; leave from just outside the true surface
				const Ball& b = balls[ball];
				const bvhvec3 N = tinybvh_normalize( p.O + h.t * p.D - b.c );
				if (++p.depth == MAXDEPTH) continue;
				const bool specular = b.mirror || RandomFloat( p.seed ) < 0.5f;
				p.T = p.T * (specular ? 0.95f : 0.8f);
				p.O = b.c + N * (b.r * 1.002f), p.D = specular ? p.D - 2 * tinybvh_dot( p.D, N ) * N : CosineDir( N, p.seed );
				out[k++] = p;
				continue;
			}
			const bvhvec3 a = tris[h.prim * 3], b = tris[h.prim * 3 + 1], c = tris[h.prim * 3 + 2];
			bvhvec3 N = tinybvh_normalize( tinybvh_cross( b - a, c - a ) );
			if (tinybvh_dot( N, p.D ) > 0) N = -N;
			p.T = p.T * Albedo( h.prim, h.u, h.v );
			if (++p.depth == MAXDEPTH) continue;
			p.O = p.O + h.t * p.D + N * 0.002f, p.D = CosineDir( N, p.seed );
			out[k++] = p;
		}
		const uint32_t base = count.fetch_add( k );
		for (uint32_t j = 0; j < k; j++) packed[part][base + j] = out[j], rays[base + j] = { out[j].O, BVH_FAR, out[j].D, 0xffff };
		sink += (uint32_t)burn;
	} );
	std::swap( path[part], packed[part] );
	live[part] = count;
}

static double Busy() { double b = 0; for (double t : pool->busy) b += t; return b; } // summed over the threads

// Batches: submit a part's rays; serial mode waits for them right away. CPU_ONLY traces them right here.
#if MODE == CPU_ONLY
static void WaitFor( const uint32_t ) {}
static void Trace( const uint32_t part )
{
	const double b0 = Busy();
	const GPURay* rays = Rays( part );
	GPUHit* hits = cpuHits[part].data();
	pool->Run( live[part], [&]( uint32_t i0, uint32_t n ) {
		for (uint32_t i = i0; i < i0 + n; i++)
		{
			Ray r( rays[i].O, rays[i].D, rays[i].tmax );
			bvh8.Intersect( r );
			hits[i] = { r.hit.t, r.hit.u, r.hit.v, r.hit.prim };
		}
	} );
	load.trace += Busy() - b0;
}
#else
static void WaitFor( const uint32_t part )
{
	if (!inFlight[part]) return;
	tracer.Wait( part );
	double up, kernel, back;
	tracer.Timing( part, up, kernel, back );
	load.copies += up + back, load.kernel += kernel, inFlight[part] = false;
}
static void Trace( const uint32_t part )
{
	if (!live[part]) return;
	tracer.Submit( part, live[part] ), inFlight[part] = true;
	if (!overlap) WaitFor( part );
}
#endif
#endif // MODE != GPU_ONLY

// One sample per pixel, then the tone-mapped image
#if MODE == GPU_ONLY
static double EventMs( cl_event e ) // device time of a command; the kernel queue profiles
{
	cl_ulong t0 = 0, t1 = 0;
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_START, sizeof( t0 ), &t0, 0 );
	clGetEventProfilingInfo( e, CL_PROFILING_COMMAND_END, sizeof( t1 ), &t1, 0 );
	clReleaseEvent( e );
	return (t1 - t0) * 1e-6;
}
static void Frame( uint32_t* buf )
{
	const double t0 = Now();
	load = {}, spp++;
	const bvhvec4 e( eye, 0 ), q0( p0, 0 ), q1( p1, 0 ), q2( p2, 0 );
	tinyocl::Buffer** g = gpu;
	render->SetArguments( g[0], g[1], spp, exposure / spp, g[2], g[3], g[4], g[5], g[6], g[7], g[8], g[9], g[10],
		textures[0].width, textures[0].height, g[11], g[12], skyW, skyH, e, q0, q1, q2 );
	cl_event k = 0;
	render->Run2D( tinyocl::oclint2( W, H ), tinyocl::oclint2( 32, 4 ), 0, &k );
	clFinish( tinyocl::Kernel::GetQueue() );
	const double t1 = Now();
	g[1]->CopyFromDevice(); // the image, for the window
	memcpy( buf, gpuPixels.data(), PIXELS * 4 );
	load.ms = Now() - t0, load.kernel = EventMs( k ), load.copies = Now() - t1;
}
static void Restart()
{
	std::fill( gpuAccum.begin(), gpuAccum.end(), bvhvec4( 0 ) ), spp = 0;
	if (gpu[0]) gpu[0]->CopyToDevice();
}
#else
static void Frame( uint32_t* buf )
{
	const double t0 = Now(), busy0 = Busy();
	load.copies = load.kernel = load.trace = 0, spp++;
	for (uint32_t p = 0; p < parts; p++) Generate( p ), Trace( p );
	for (bool more = true; more;)
	{
		more = false;
		for (uint32_t p = 0; p < parts; p++) if (live[p]) WaitFor( p ), Shade( p ), Trace( p ), more = true;
	}
	const float scale = exposure / spp;
	pool->Run( PIXELS, [&]( uint32_t i0, uint32_t n ) {
		for (uint32_t i = i0; i < i0 + n; i++)
		{
			const bvhvec3 x = accum[i] * scale; // ACES (Narkowicz), then gamma
			auto C = [&]( float c ) { c = (c * (2.51f * c + 0.03f)) / (c * (2.43f * c + 0.59f) + 0.14f); return (uint32_t)(powf( tinybvh_min( tinybvh_max( c, 0.0f ), 1.0f ), 1 / 2.2f ) * 255.0f + 0.5f); };
			buf[i] = (C( x.x ) << 16) | (C( x.y ) << 8) | C( x.z );
		}
	} );
	const double threads = (double)pool->threads.size();
	load.ms = Now() - t0, load.cpu = (Busy() - busy0 - load.trace) / threads, load.trace /= threads;
}

static void Restart() { std::fill( accum.begin(), accum.end(), bvhvec3( 0 ) ), spp = 0; }
#endif

// Text in a 3x5 pixel font, scaled 2x: digits and the capitals the labels use
static void DrawText( uint32_t* buf, uint32_t x, const uint32_t y, const char* text, const uint32_t color )
{
	static const char* glyph = "0123456789ACDEGHIKLMNOPRSTUV%. ";
	static const uint16_t bits[] = { 0x7b6f, 0x2c97, 0x73e7, 0x73cf, 0x5bc9, 0x79cf, 0x79ef, 0x7249, 0x7bef, 0x7bcf, 0x2bed, 0x7927,
		0x6b6e, 0x79a7, 0x796f, 0x5bed, 0x7497, 0x5bad, 0x4927, 0x5fed, 0x6b6d, 0x7b6f, 0x7be4, 0x6bad, 0x79cf, 0x7492, 0x5b6f, 0x5b6a,
		0x52a5, 0x0002, 0x0000 };
	for (; *text; text++, x += 8)
	{
		const char* g = strchr( glyph, *text );
		const uint16_t b = g ? bits[g - glyph] : 0;
		for (uint32_t py = 0; py < 10; py++) for (uint32_t px = 0; px < 6; px++)
			if (b & (0x4000 >> ((py / 2) * 3 + px / 2))) buf[x + px + (y + py) * W] = color;
	}
}

// The load bars: a dark panel at the bottom left with the mode and the frame time, and per side
// the busy share of the frame time
static void DrawBars( uint32_t* buf, const Load& l )
{
#if MODE == CPU_ONLY
	const double share[3] = { l.cpu / l.ms, l.trace / l.ms, 0 };
	const char* label[3] = { "CPU SHADING", "CPU TRACE", "GPU IDLE" };
	const char* mode = "ALL CPU";
#elif MODE == GPU_ONLY
	const double share[3] = { 0, l.copies / l.ms, l.kernel / l.ms };
	const char* label[3] = { "CPU IDLE", "COPIES", "GPU KERNEL" };
	const char* mode = "ALL GPU";
#else
	const double share[3] = { l.cpu / l.ms, l.copies / l.ms, l.kernel / l.ms };
	const char* label[3] = { "CPU SHADING", "COPIES", "GPU TRACE" };
	const char* mode = overlap ? "OVERLAPPED" : "SERIAL";
#endif
	const uint32_t color[3] = { 0xff9020, 0x40a0ff, 0x50e050 }, x0 = 16, w = 400, h = 12, gap = 8, y0 = H - 16 - 3 * (h + gap);
	for (uint32_t y = y0 - 2 * gap - 10; y < H - 16; y++) for (uint32_t x = x0 - gap; x < x0 + w + 150; x++)
		buf[x + y * W] = (buf[x + y * W] >> 2) & 0x3f3f3f;
	char text[64];
	snprintf( text, sizeof( text ), "%s  %.1f MS", mode, l.ms );
	DrawText( buf, x0, y0 - gap - 10, text, 0xffffff );
	for (uint32_t b = 0; b < 3; b++)
	{
		const uint32_t filled = (uint32_t)(tinybvh_min( 1.0, share[b] ) * w), y1 = y0 + b * (h + gap);
		for (uint32_t y = y1; y < y1 + h; y++) for (uint32_t x = 0; x < w; x++)
			buf[x0 + x + y * W] = x < filled ? color[b] : (x % 40 == 39 ? 0x606060 : 0x202020);
		snprintf( text, sizeof( text ), "%s %.0f%%", label[b], 100 * share[b] );
		DrawText( buf, x0 + w + 10, y1 + 1, text, color[b] );
	}
}

// Crater City from its TBLB blob (tools/gltf2blob): moved so that 'spot' lands at the origin, then scaled.
// The blob holds the texture at 2048 x 2048; 'jpeg' is the full-size original, used instead when it loads.
static void LoadTerrain( const char* file, const char* jpeg, const bvhvec3 spot, const float scale )
{
	std::fstream s{ file, s.binary | s.in };
	uint32_t hdr[6]; // magic "TBLB", version, triCount, materialCount, textureCount, texelCount
	if (!s.read( (char*)hdr, sizeof( hdr ) ) || hdr[0] != 0x424c4254 || hdr[1] != 1) { printf( "%s: not a TBLB v1 blob\n", file ); exit( 1 ); }
	struct BlobMaterial { uint32_t color; int32_t texture; uint32_t flags; float opacity; };
	struct BlobTexture { uint32_t width, height, firstTexel, pad; };
	const size_t first = tris.size() / 3, n = hdr[2];
	std::vector<BlobMaterial> mats( hdr[3] );
	std::vector<BlobTexture> texs( hdr[4] );
	tris.resize( (first + n) * 3 ), uvs.resize( (first + n) * 6 ), texels.resize( hdr[5] );
	s.read( (char*)&tris[first * 3], n * 48 ), s.read( (char*)&uvs[first * 6], n * 24 );
	s.read( (char*)mats.data(), mats.size() * sizeof( BlobMaterial ) ), s.read( (char*)texs.data(), texs.size() * sizeof( BlobTexture ) );
	s.read( (char*)texels.data(), texels.size() * 4 );
	if (!s) { printf( "%s: truncated\n", file ); exit( 1 ); }
	for (const BlobTexture& t : texs) textures.push_back( { t.width, t.height, t.firstTexel } );
	int w = 0, h = 0, c = 0;
	if (uint8_t* p = texs.size() == 1 ? stbi_load( jpeg, &w, &h, &c, 3 ) : nullptr) // rows top first, as the blob's
	{
		texels.resize( (size_t)w * h ), textures[0] = { (uint32_t)w, (uint32_t)h, 0 };
		for (size_t i = 0; i < texels.size(); i++) texels[i] = (uint32_t)p[i * 3] << 16 | (uint32_t)p[i * 3 + 1] << 8 | p[i * 3 + 2];
		stbi_image_free( p );
	}
	const uint32_t base = (uint32_t)materials.size();
	for (const BlobMaterial& m : mats) materials.push_back( { Linear( m.color ), m.texture } );
	triMaterial.resize( first + n );
	for (size_t t = first; t < first + n; t++)
	{
		triMaterial[t] = base + tinybvh_as_uint( tris[t * 3].w );
		for (int k = 0; k < 3; k++) tris[t * 3 + k] = bvhvec4( (bvhvec3( tris[t * 3 + k] ) - spot) * scale, 0 );
	}
	printf( "%s: %zu triangles, texture %u x %u\n", file, n, textures.empty() ? 0 : textures[0].width, textures.empty() ? 0 : textures[0].height );
}

// A .bin mesh (uint count, then 3 float4 vertices per triangle), one color, scaled to 'height' with its feet at 'pos'
static void AddMesh( const char* file, const float height, const bvhvec3 pos, const bvhvec3 color )
{
	std::fstream s{ file, s.binary | s.in };
	uint32_t n = 0;
	s.read( (char*)&n, 4 );
	const size_t first = tris.size() / 3;
	tris.resize( (first + n) * 3 ), uvs.resize( (first + n) * 6, 0 ), triMaterial.resize( first + n, (uint32_t)materials.size() );
	s.read( (char*)&tris[first * 3], n * 48 );
	if (!s) { printf( "%s: truncated\n", file ); exit( 1 ); }
	bvhvec3 lo( 1e30f ), hi( -1e30f );
	for (size_t i = first * 3; i < tris.size(); i++) lo = tinybvh_min( lo, bvhvec3( tris[i] ) ), hi = tinybvh_max( hi, bvhvec3( tris[i] ) );
	const float scale = height / (hi.y - lo.y);
	const bvhvec3 feet( (lo.x + hi.x) * 0.5f, lo.y, (lo.z + hi.z) * 0.5f );
	for (size_t i = first * 3; i < tris.size(); i++) tris[i] = bvhvec4( (bvhvec3( tris[i] ) - feet) * scale + pos, 0 );
	materials.push_back( { color, -1 } );
	printf( "%s: %u triangles\n", file, n );
}

// A unit sphere as triangles: an icosahedron, each face split in 4 'level' times.
static std::vector<bvhvec3> Icosphere( const int level )
{
	const float t = 1.618034f;
	const bvhvec3 v[12] = { { -1, t, 0 }, { 1, t, 0 }, { -1, -t, 0 }, { 1, -t, 0 }, { 0, -1, t }, { 0, 1, t },
		{ 0, -1, -t }, { 0, 1, -t }, { t, 0, -1 }, { t, 0, 1 }, { -t, 0, -1 }, { -t, 0, 1 } };
	const int f[60] = { 0, 11, 5, 0, 5, 1, 0, 1, 7, 0, 7, 10, 0, 10, 11, 1, 5, 9, 5, 11, 4, 11, 10, 2, 10, 7, 6, 7, 1, 8,
		3, 9, 4, 3, 4, 2, 3, 2, 6, 3, 6, 8, 3, 8, 9, 4, 9, 5, 2, 4, 11, 6, 2, 10, 8, 6, 7, 9, 8, 1 };
	std::vector<bvhvec3> s;
	for (int i : f) s.push_back( tinybvh_normalize( v[i] ) );
	for (int l = 0; l < level; l++)
	{
		std::vector<bvhvec3> n;
		for (size_t i = 0; i < s.size(); i += 3)
		{
			const bvhvec3 a = s[i], b = s[i + 1], c = s[i + 2];
			const bvhvec3 ab = tinybvh_normalize( a + b ), bc = tinybvh_normalize( b + c ), ca = tinybvh_normalize( c + a );
			for (const bvhvec3& q : { a, ab, ca, ab, b, bc, ca, bc, c, ab, bc, ca }) n.push_back( q );
		}
		s.swap( n );
	}
	return s;
}

// Reflective balls resting on the terrain. Each starts somewhere in view and rolls downhill: greedy steps on
// the height its centre would rest at, until no step drops more than a slope of 1 in 12 (about 5 degrees,
// rolling resistance), so balls also stop on flat ground, not all in the deepest hollow. No ball touches the
// bunny, another ball, or the line of sight to the bunny. Largest first; half mirrors, half diffuse + specular.
static void AddBalls( const uint32_t count, const float rMin, const float rMax, const uint32_t terrainTris, const float bunnyR )
{
	BVH ground;
	ground.Build( tris.data(), terrainTris );
	auto Ground = [&]( const float x, const float z ) {
		Ray r( bvhvec3( x, 1000, z ), bvhvec3( 0, -1, 0 ) );
		ground.Intersect( r );
		return r.hit.t < BVH_FAR ? 1000 - r.hit.t : -1e30f;
	};
	auto Rest = [&]( const float x, const float z, const float r ) { // the centre's height at rest; 1e30: off the terrain
		float y = Ground( x, z ) + r;
		for (int ring = 1; ring <= 3; ring++) for (int k = 0; k < 8 * ring; k++)
		{
			const float d = r * ring / 3, a = 6.2831853f * (k + 0.5f * ring) / (8 * ring), g = Ground( x + d * cosf( a ), z + d * sinf( a ) );
			y = tinybvh_max( y, g + sqrtf( tinybvh_max( 0.0f, r * r - d * d ) ) );
		}
		return y < -1e29f ? 1e30f : y;
	};
	auto Free = [&]( const float x, const float y, const float z, const float r ) {
		if (x * x + z * z < (r + bunnyR) * (r + bunnyR)) return false; // the bunny stands at the origin
		const bvhvec3 e( eye.x, 0, eye.z ), q = bvhvec3( x, 0, z ) - e, toBunny = -e; // keep the view of the bunny clear
		const float along = tinybvh_dot( q, toBunny ) / tinybvh_dot( toBunny, toBunny );
		if (along > 0 && along < 1 && tinybvh_length( q - toBunny * along ) < r + bunnyR) return false;
		for (const Ball& b : balls) if (tinybvh_length( bvhvec3( x, y, z ) - b.c ) < r + b.r) return false;
		return true;
	};
	const bvhvec3 fwd = tinybvh_normalize( bvhvec3( view.x, 0, view.z ) ), side( -fwd.z, 0, fwd.x );
	uint32_t seed = 12345;
	for (uint32_t i = 0; i < count; i++)
	{
		const float r = rMax * powf( rMin / rMax, i / (count - 1.0f) );
		for (int attempt = 0; attempt < 100; attempt++)
		{
			const float d = 12 + 50 * RandomFloat( seed ), s = (2 * RandomFloat( seed ) - 1) * 0.6f * d;
			float x = eye.x + fwd.x * d + side.x * s, z = eye.z + fwd.z * d + side.z * s, y = Rest( x, z, r );
			if (y > 1e29f || !Free( x, y, z, r )) continue;
			for (float step = 0.5f * r; step > 0.02f * r;)
			{
				float bx = x, by = y, bz = z;
				for (int k = 0; k < 8; k++)
				{
					const float nx = x + step * cosf( k * 0.785398f ), nz = z + step * sinf( k * 0.785398f ), ny = Rest( nx, nz, r );
					if (ny < by && y - ny > step / 12 && Free( nx, ny, nz, r )) bx = nx, by = ny, bz = nz;
				}
				if (by < y) x = bx, y = by, z = bz; else step *= 0.5f;
			}
			balls.push_back( { bvhvec3( x, y, z ), r, i % 2 == 0 } );
			break;
		}
	}
	const std::vector<bvhvec3> fine = Icosphere( 4 ), coarse = Icosphere( 3 ); // 5120 and 1280 triangles
	for (int i = 0; i < (int)balls.size(); i++)
	{
		const Ball& b = balls[i];
		const std::vector<bvhvec3>& s = b.r > 2 ? fine : coarse;
		for (const bvhvec3& q : s) tris.push_back( bvhvec4( b.c + q * b.r, 0 ) );
		uvs.resize( tris.size() * 2, 0 ), triMaterial.resize( tris.size() / 3, (uint32_t)materials.size() );
		materials.push_back( { bvhvec3( 0.9f ), -1, i } );
	}
	printf( "%zu balls of %u placed, radius %.2f to %.2f, %zu triangles in all\n", balls.size(), count, rMin, rMax, tris.size() / 3 );
}

// Sky from the float cache of the foliage example's SkyDome: int width, int height, then RGB floats holding sqrt( radiance )
static void LoadSky( const char* file )
{
	std::fstream s{ file, s.binary | s.in };
	s.read( (char*)&skyW, 4 ), s.read( (char*)&skyH, 4 );
	if (!s || skyW <= 0 || skyH <= 0) { printf( "%s: no sky\n", file ); exit( 1 ); }
	sky.resize( (size_t)skyW * skyH * 3 );
	s.read( (char*)sky.data(), sky.size() * 4 );
	for (float& c : sky) c *= c;
}

// The GPU's hits against the CPU's for a sample of primary rays: the shading needs prim, u and v, not only t.
#if MODE == HYBRID
static void CheckHits()
{
	Generate( 0 );
	tracer.Submit( 0, live[0] ), tracer.Wait( 0 );
	uint32_t tested = 0, hitMiss = 0, prim = 0, uvOff = 0;
	float maxUV = 0;
	for (uint32_t i = 0; i < live[0]; i += 61, tested++)
	{
		Ray r( path[0][i].O, path[0][i].D );
		bvh.Intersect( r );
		const GPUHit& h = tracer.Hits( 0 )[i];
		const bool cpuHit = r.hit.t < BVH_FAR, gpuHit = h.t < BVH_FAR;
		if (cpuHit != gpuHit) { hitMiss++; continue; }
		if (!cpuHit) continue;
		if (r.hit.prim != h.prim) { prim++; continue; }
		const float d = tinybvh_max( fabsf( r.hit.u - h.u ), fabsf( r.hit.v - h.v ) );
		maxUV = tinybvh_max( maxUV, d ), uvOff += d > 1e-3f ? 1 : 0;
	}
	printf( "GPU hits against the CPU's (%u primary rays): %u hit/miss, %u prim, %u u/v differences (max %.2g)\n", tested, hitMiss, prim, uvOff, maxUV );
	spp = 0;
}
#endif

// Headless: rounds of frames per mode, interleaved; the median frame time and the busy shares per mode.
static void Bench( const uint32_t frames, const char* ppm )
{
	const int modes = MODE == HYBRID ? 2 : 1, last = modes - 1; // HYBRID: serial, then overlapped
	std::vector<uint32_t> img[2] = { std::vector<uint32_t>( PIXELS ), std::vector<uint32_t>( PIXELS ) };
	for (int i = 0; i < modes; i++) overlap = i == 1, Restart(), Frame( img[i].data() ); // warm-up
	std::vector<Load> runs[2];
	for (int round = 0; round < 5; round++) for (int mode = 0; mode < modes; mode++)
	{
		overlap = mode == 1, Restart();
		for (uint32_t f = 0; f < frames; f++) Frame( img[mode].data() ), runs[mode].push_back( load );
	}
	Load median[2];
	for (int mode = 0; mode < modes; mode++)
	{
		std::vector<Load>& r = runs[mode];
		std::sort( r.begin(), r.end(), []( const Load& a, const Load& b ) { return a.ms < b.ms; } );
		const Load& m = median[mode] = r[r.size() / 2];
		if constexpr (MODE == CPU_ONLY) printf( "cpu only   %u threads, work %u: median %.2f ms per frame (min %.2f); busy: shading %.0f%%, trace %.0f%%\n",
			(uint32_t)pool->threads.size(), work, m.ms, r[0].ms, 100 * m.cpu / m.ms, 100 * m.trace / m.ms );
		else if constexpr (MODE == GPU_ONLY) printf( "gpu only: median %.2f ms per frame (min %.2f); kernel %.2f ms, read-back %.2f ms\n",
			m.ms, r[0].ms, m.kernel, m.copies );
		else printf( "%-10s %u parts, work %u: median %.2f ms per frame (min %.2f); busy: CPU %.0f%%, copies %.0f%%, kernel %.0f%%\n",
			mode ? "overlapped" : "serial", parts, work, m.ms, r[0].ms, 100 * m.cpu / m.ms, 100 * m.copies / m.ms, 100 * m.kernel / m.ms );
	}
	if constexpr (MODE == HYBRID) // the same frames in both modes give the same image: each path carries its own random seed
	{
		uint32_t diff = 0;
		for (uint32_t i = 0; i < PIXELS; i++) diff += img[0][i] != img[1][i] ? 1 : 0;
		printf( "serial and overlapped images after %u frames: %u pixels differ\n", frames, diff );
	}
	if (!ppm) return;
	DrawBars( img[last].data(), median[last] ); // as the viewer shows them
	FILE* f = fopen( ppm, "wb" );
	if (!f) return;
	fprintf( f, "P6\n%u %u\n255\n", W, H );
	for (uint32_t c : img[last]) fputc( (c >> 16) & 255, f ), fputc( (c >> 8) & 255, f ), fputc( c & 255, f );
	fclose( f );
}

// Application init
void Init()
{
	setvbuf( stdout, 0, _IONBF, 0 );
	const double t0 = Now();
	int argc = __argc;
	char** argv = __argv;
	GPUTracer::Settings settings;
	unsigned threads = tinybvh_max( 2u, std::thread::hardware_concurrency() ) - 1; // one thread stays free for the driver
	while (argc >= 3 && (!strcmp( argv[1], "gpu" ) || !strcmp( argv[1], "parts" ) || !strcmp( argv[1], "work" ) || !strcmp( argv[1], "threads" )))
	{
		if (argv[1][0] == 'g') settings.vendor = argv[2];
		else if (argv[1][0] == 't') threads = (unsigned)tinybvh_max( atoi( argv[2] ), 1 );
		else if (argv[1][0] == 'p') parts = tinybvh_min( tinybvh_max( atoi( argv[2] ), 1 ), 3 );
		else work = (uint32_t)tinybvh_max( atoi( argv[2] ), 0 );
		argc -= 2, argv += 2;
	}
	for (int i = 0; i < 256; i++) linear[i] = powf( i / 255.0f, 2.2f );
	LoadTerrain( "./testdata/cratercity/cratercity.blob", "./testdata/cratercity/textures/Scene_-_Root_baseColor.jpeg", bvhvec3( 14.9f, 14.19f, 12.0f ), 3.0f );
	const uint32_t terrainTris = (uint32_t)tris.size() / 3;
	AddMesh( "./testdata/bunny.bin", 10.0f, bvhvec3( 0, -0.3f, 0 ), bvhvec3( 0.8f ) ); // 10 units tall
	AddBalls( 50, 0.75f, 3.5f, terrainTris, 5.0f ); // diameters 15% to 70% of the bunny's height
	LoadSky( "./testdata/sky_15.hdr.bin" );
	const double t1 = Now();
#if MODE == CPU_ONLY
	threads = tinybvh_max( 1u, std::thread::hardware_concurrency() ), parts = 1; // no driver thread to leave free
	bvh8.Build( tris.data(), (uint32_t)tris.size() / 3 );
	printf( "BVH8_CPU: %u triangles in %.0f ms\n", (uint32_t)tris.size() / 3, Now() - t1 );
	settings.capacity = PIXELS;
	cpuRays[0].resize( PIXELS ), cpuHits[0].resize( PIXELS );
#elif MODE == GPU_ONLY
	if (!tinyocl::Kernel::InitCL( settings.vendor )) { printf( "no usable OpenCL device\n" ); exit( 1 ); }
	gpuBVH.Build( tris.data(), (uint32_t)tris.size() / 3 );
	printf( "BVH_GPU: %u triangles in %.0f ms\n", (uint32_t)tris.size() / 3, Now() - t1 );
	for (const Material& m : materials) gpuMats.push_back( bvhvec4( m.color, tinybvh_as_float( m.texture ) ) ), gpuMatBall.push_back( m.ball );
	for (const Ball& b : balls) gpuBalls.push_back( bvhvec4( b.c, b.mirror ? -b.r : b.r ) );
	auto Up = []( const size_t bytes, void* p ) { tinyocl::Buffer* b = new tinyocl::Buffer( (unsigned)bytes, p ); b->CopyToDevice(); return b; };
	gpu[0] = Up( PIXELS * sizeof( bvhvec4 ), gpuAccum.data() ), gpu[1] = new tinyocl::Buffer( PIXELS * 4, gpuPixels.data() );
	gpu[2] = Up( gpuBVH.usedNodes * sizeof( BVH_GPU::BVHNode ), gpuBVH.bvhNode );
	gpu[3] = Up( gpuBVH.idxCount * 3 * sizeof( bvhvec4 ), (void*)gpuBVH.orderedVerts.data );
	gpu[4] = Up( tris.size() * sizeof( bvhvec4 ), tris.data() ), gpu[5] = Up( uvs.size() * 4, uvs.data() );
	gpu[6] = Up( triMaterial.size() * 4, triMaterial.data() ), gpu[7] = Up( gpuMats.size() * sizeof( bvhvec4 ), gpuMats.data() );
	gpu[8] = Up( gpuMatBall.size() * 4, gpuMatBall.data() ), gpu[9] = Up( gpuBalls.size() * sizeof( bvhvec4 ), gpuBalls.data() );
	gpu[10] = Up( texels.size() * 4, texels.data() ), gpu[11] = Up( sizeof( linear ), linear ), gpu[12] = Up( sky.size() * 4, sky.data() );
	render = new tinyocl::Kernel( "kernels/cpugpu.cl", "Render" );
	settings.capacity = 1, parts = 1; // no paths on the CPU
#else
	bvh.Build( tris.data(), (uint32_t)tris.size() / 3 );
	printf( "BVH: %u triangles in %.0f ms\n", bvh.triCount, Now() - t1 );
	settings.capacity = (PIXELS + parts - 1) / parts, settings.slots = parts;
	if (!tracer.Init( bvh, settings )) { printf( "no usable OpenCL device\n" ); exit( 1 ); }
#endif
	pool = new Pool( threads );
	for (uint32_t p = 0; p < parts; p++) path[p].resize( settings.capacity ), packed[p].resize( settings.capacity );
#if MODE == CPU_ONLY
	printf( "CPU only, %u threads, startup %.2f s\n", threads, (Now() - t0) * 0.001 );
	SetView();
#elif MODE == GPU_ONLY
	printf( "GPU only (BVH_GPU), startup %.2f s\n", (Now() - t0) * 0.001 );
	SetView();
#else
	const BVHType l = tracer.Layout();
	printf( "GPU layout %s, %u shading threads, %u parts, startup %.2f s\n", l == LAYOUT_CWBVH8_AMD_HW ? "CWBVH8_AMD_HW" : l == LAYOUT_BVH4_AMD_HW ?
		"BVH4_AMD_HW" : l == LAYOUT_CWBVH ? "CWBVH" : l == LAYOUT_BVH4_GPU ? "BVH4_GPU" : "BVH_GPU", threads, parts, (Now() - t0) * 0.001 );
	SetView();
	CheckHits();
#endif
	if (argc >= 3 && !strcmp( argv[1], "bench" ))
	{
		Bench( tinybvh_max( atoi( argv[2] ), 1 ), argc >= 4 ? argv[3] : nullptr );
		exit( 0 );
	}
}

// Keyboard handling
static bool UpdateCamera( const float dt, fenster& f )
{
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( view, bvhvec3( 0, 1, 0 ) ) ), up = 0.8f * tinybvh_cross( right, view );
	const float spd = 10.0f * dt;
	bool moved = false;
	if (f.keys['A'] || f.keys['D']) eye += right * (f.keys['D'] ? spd : -spd), moved = true;
	if (f.keys['W'] || f.keys['S']) eye += view * (f.keys['W'] ? spd : -spd), moved = true;
	if (f.keys['R'] || f.keys['F']) eye += up * 2.0f * (f.keys['R'] ? spd : -spd), moved = true;
	if (f.keys[20] || f.keys[19]) view = tinybvh_normalize( view + right * (f.keys[19] ? 0.1f : -0.1f) * spd ), moved = true;
	if (f.keys[17] || f.keys[18]) view = tinybvh_normalize( view + up * (f.keys[18] ? 0.1f : -0.1f) * spd ), moved = true;
	if (moved) SetView();
	return moved;
}

// Application Tick
void Tick( float dt, fenster& f, uint32_t* buf )
{
	static bool down[256] = {};
	auto Pressed = [&]( int k ) { const bool p = f.keys[k] && !down[k]; down[k] = f.keys[k] != 0; return p; };
	if (UpdateCamera( dt, f )) Restart();
	if (Pressed( 'O' ) && MODE == HYBRID) overlap = !overlap;
	if (Pressed( '=' )) work = work ? work * 2 : 64;
	if (Pressed( '-' )) work = work > 64 ? work / 2 : 0;
	Frame( buf );
	static Load avg;
	const double a = avg.ms > 0 ? 0.9 : 0;
	avg.ms = a * avg.ms + (1 - a) * load.ms, avg.cpu = a * avg.cpu + (1 - a) * load.cpu;
	avg.copies = a * avg.copies + (1 - a) * load.copies, avg.kernel = a * avg.kernel + (1 - a) * load.kernel;
	avg.trace = a * avg.trace + (1 - a) * load.trace;
	DrawBars( buf, avg );
	static float sinceTitle = 1;
	if ((sinceTitle += dt) < 0.25f) return;
	sinceTitle = 0;
	char title[256];
	snprintf( title, sizeof( title ), "TinyBVH CPU+GPU | %s | %.1f ms | CPU %.0f%% copies %.0f%% kernel %.0f%% | O: serial/overlapped, +/-: shading work (%u) | Crater City by artfromheath, CC-BY-4.0",
		MODE == CPU_ONLY ? "CPU only" : overlap ? "overlapped" : "serial", avg.ms, 100 * avg.cpu / avg.ms, 100 * avg.copies / avg.ms, 100 * avg.kernel / avg.ms, work );
	fenster_update_title( &f, title );
}

// Application Shutdown
void Shutdown() { delete pool; }
