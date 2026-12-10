// Voxels with TinyBVH: a VoxelSet is a 256x256x256 grid of colours in three levels, traversed by rays without a BVH. A
// Lego car, loaded from a zlib-compressed file, spins under a fixed light while snow falls on it: the voxels change
// every frame, and the VoxelSet only needs a cheap update of its top grid. zlib: Windows links the prebuilt library in
// external/zlib (from the repository root, use /Iexternal/zlib and external/zlib/libz-static.lib), elsewhere the
// system zlib. Build using:
// Windows: cl /O2 /MD /EHsc /std:c++17 /I. /I.. /I../external/zlib minimal_voxel.cpp user32.lib gdi32.lib ../external/zlib/libz-static.lib
// Linux:   g++ -O2 -std=c++17 -pthread -I. -I.. minimal_voxel.cpp -o minimal_voxel -lX11 -lz
// Apple:   clang++ -O2 -std=c++17 -I. -I.. minimal_voxel.cpp -o minimal_voxel -framework Cocoa -lz

#define FENSTER_APP_IMPLEMENTATION // fenster opens the window and calls Init, Tick and Shutdown.
#define SCRWIDTH 800
#define SCRHEIGHT 600
#include "external/fenster.h" // Header-only, cross-platform graphics.
#define TINYBVH_IMPLEMENTATION // Add this line to one source file in your project.
#include "tiny_bvh.h"
#include <algorithm> // shuffle, for the snow
#include <cmath> // cosf, sinf
#include <cstdio> // printf
#include <random> // mt19937, for the snow
#include <string> // string, to try ../ when a file is not in ./
#include <thread> // thread, to use all CPU cores
#include <vector> // vector, for the car, the snow and the threads
#include <zlib.h> // gzopen, gzread: the voxel file is compressed

using namespace tinybvh; // Or prepend tinybvh:: to every TinyBVH object.

// The voxel object. It always spans (0,0,0) to (1,1,1) in its own space. The car is a 128^3 grid in the corner of
// this 256^3 object, so its center is 64 / 256 = 0.25 on each axis; y = 0.21 aims lower, to center it on screen.
// The camera: the eye and three corners of the screen. The direction towards the light.
static VoxelSet voxels;
static const bvhvec3 carCenter( 0.25f, 0.21f, 0.25f );
static bvhvec3 eye( 0.25f, 0.5f, -0.5f ), topLeft, topRight, bottomLeft, toLight;
// A copy of the car's grid, to see where snow can fall: the VoxelSet can be written, but not read back.
static std::vector<uint32_t> grid;
static bvhint3 size; // the car's grid size in voxels: 128^3
// The snow: where each flake starts, in order, and the flakes that are falling.
static std::vector<bvhint3> snowStarts;
static size_t nextFlake = 0;
static std::vector<bvhint3> flakes;

// Helpers: load a voxel file (three ints: the size, then one 0xRRGGBB colour per voxel, 0 for empty) from ./, ../ or
// ../../; read and write a voxel of the car (write: in the copy and in the VoxelSet); turn a vector around the
// vertical axis by angle a (radians).
static bool LoadVoxels( const char* file )
{
	gzFile f = gzopen( file, "rb" );
	if (!f) f = gzopen( (std::string( "../" ) + file).c_str(), "rb" );
	if (!f) f = gzopen( (std::string( "../../" ) + file).c_str(), "rb" );
	if (!f || gzread( f, &size, sizeof( size ) ) != sizeof( size )) return false;
	if (size.x > VoxelSet::objectDim || size.y > VoxelSet::objectDim || size.z > VoxelSet::objectDim) return false;
	grid.resize( (size_t)size.x * size.y * size.z );
	gzread( f, grid.data(), (unsigned)grid.size() * 4 );
	gzclose( f );
	for (int z = 0; z < size.z; z++) for (int y = 0; y < size.y; y++) for (int x = 0; x < size.x; x++)
		if (uint32_t c = grid[x + y * size.x + z * size.x * size.y]) voxels.Set( x, y, z, c );
	return true;
}
static uint32_t Get( const bvhint3& p ) { return grid[p.x + p.y * size.x + p.z * size.x * size.y]; }
static void Set( const bvhint3& p, const uint32_t c )
{
	grid[p.x + p.y * size.x + p.z * size.x * size.y] = c;
	voxels.Set( p.x, p.y, p.z, c );
}
static bvhvec3 Turn( const bvhvec3& v, const float a )
{
	const float c = cosf( a ), s = sinf( a );
	return bvhvec3( c * v.x + s * v.z, v.y, c * v.z - s * v.x );
}

void Init()
{
	// Load the car into the voxel object, then update its top grid: the coarse level that lets rays skip empty space.
	if (!LoadVoxels( "testdata/voxels/legocar.bin" ))
	{
		printf( "testdata/voxels/legocar.bin: not found, or larger than the voxel object\n" );
		exit( 1 );
	}
	voxels.UpdateTopGrid();
	// Aim the camera at the middle of the car: the screen corners, 2.3 units in front of the eye.
	const bvhvec3 view = tinybvh_normalize( carCenter - eye );
	const bvhvec3 right = tinybvh_normalize( tinybvh_cross( bvhvec3( 0, 1, 0 ), view ) );
	const bvhvec3 up = ((float)SCRHEIGHT / SCRWIDTH) * tinybvh_cross( view, right ); // the screen is 4:3
	const bvhvec3 center = eye + 2.3f * view;
	topLeft = center - right + up, topRight = center + right + up, bottomLeft = center - right - up;
	toLight = tinybvh_normalize( bvhvec3( 1, 2, -3 ) ); // from the right, above, and behind the camera
	// Plan the snow: three flakes for every column that holds part of the car. Each of the three rounds visits all
	// those columns in a new random order, so the flakes land at random spots, but cover the car evenly.
	std::vector<bvhint3> columns; // the top voxel of each column
	for (int z = 0; z < size.z; z++) for (int x = 0; x < size.x; x++) for (int y = 0; y < size.y; y++)
		if (Get( bvhint3( x, y, z ) )) { columns.push_back( bvhint3( x, size.y - 1, z ) ); break; }
	std::mt19937 random;
	for (int round = 0; round < 3; round++)
	{
		std::shuffle( columns.begin(), columns.end(), random );
		snowStarts.insert( snowStarts.end(), columns.begin(), columns.end() );
	}
}

// Snow, one step per frame: four new flakes start at the top of the car's grid, until every column has had its
// three. Every flake falls one voxel, or stays where it is for good once the voxel below it is filled.
static void Snow()
{
	for (int i = 0; i < 4 && nextFlake < snowStarts.size(); i++) flakes.push_back( snowStarts[nextFlake++] );
	for (size_t i = flakes.size(); i-- > 0;) // backwards, so a landed flake can be swapped with the last one
	{
		bvhint3& f = flakes[i];
		if (f.y > 0 && !Get( bvhint3( f.x, f.y - 1, f.z ) )) Set( f, 0 ), f.y--, Set( f, 0xffffff ); // fall, white
		else f = flakes.back(), flakes.pop_back(); // landed: it stays where it is
	}
	voxels.UpdateTopGrid(); // the coarse level must know which parts of the grid hold voxels now
}

// Render every step-th line of the screen, starting at line first. Each thread renders its own lines.
static void RenderLines( uint32_t* buf, int first, int step )
{
	for (int y = first; y < SCRHEIGHT; y += step) for (int x = 0; x < SCRWIDTH; x++)
	{
		float u = (x + 0.5f) / SCRWIDTH, v = (y + 0.5f) / SCRHEIGHT; // the center of the pixel
		bvhvec3 pixel = topLeft + u * (topRight - topLeft) + v * (bottomLeft - topLeft);
		Ray ray( eye, tinybvh_normalize( pixel - eye ) );
		voxels.Intersect( ray ); // Intersect only reads the voxels, so many threads can use them at once.
		uint32_t color = 0; // the black background
		if (ray.hit.t < BVH_FAR)
		{
			// The voxel's colour is in ray.hit.prim; GetNormal gives the normal of the face that the ray hit.
			const uint32_t c = ray.hit.prim;
			const float light = tinybvh_max( 0.0f, tinybvh_dot( voxels.GetNormal( ray ), toLight ) );
			const int r = (int)(((c >> 16) & 255) * light), g = (int)(((c >> 8) & 255) * light);
			color = (r << 16) + (g << 8) + (int)((c & 255) * light);
		}
		buf[x + y * SCRWIDTH] = color;
	}
}

void Tick( float deltaTime, fenster&, uint32_t* buf ) // deltaTime: seconds since the previous frame
{
	// The car turns once every 10 seconds. The voxels do not move: the camera and the light turn the other way
	// around the car's center, which gives the same image.
	const float turn = -6.2831853f * deltaTime / 10; // radians, this frame
	eye = carCenter + Turn( eye - carCenter, turn );
	topLeft = carCenter + Turn( topLeft - carCenter, turn );
	topRight = carCenter + Turn( topRight - carCenter, turn );
	bottomLeft = carCenter + Turn( bottomLeft - carCenter, turn );
	toLight = Turn( toLight, turn );
	if (!flakes.empty() || nextFlake < snowStarts.size()) Snow(); // snow until all of it has landed
	// One thread per CPU core; each renders every n-th line. Wait for all of them before the frame is shown.
	// Starting new threads every frame is simple, but not the fastest: a real renderer keeps them running.
	static const int threadCount = tinybvh_max( 1, (int)std::thread::hardware_concurrency() );
	std::vector<std::thread> threads;
	for (int i = 0; i < threadCount; i++) threads.emplace_back( RenderLines, buf, i, threadCount );
	for (std::thread& thread : threads) thread.join();
}

void Shutdown() {}
