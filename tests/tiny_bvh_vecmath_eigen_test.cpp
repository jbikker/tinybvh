// TinyBVH with Eigen. Eigen's types cannot be TinyBVH's vector types (TINYBVH_USE_CUSTOM_VECTOR_TYPES): TinyBVH
// reads .x members, Eigen has x() functions, and Eigen's * is a matrix product. So TinyBVH keeps its own types and
// Eigen data goes in at the API: a Matrix4Xf vertex array as bvhvec4 without a copy, a Matrix3Xf after one copy
// into a Matrix4Xf, rays from Vector3f, and an instance transform as a row-major Matrix4f. BVH::Build and BuildHQ
// on Sponza must give bit-identical Intersect hits to the plain bvhvec4 vertices read from the file.
// Usage: tiny_bvh_vecmath_eigen_test [scene] - default ./testdata/cryteksponza.bin.

#define _CRT_SECURE_NO_WARNINGS // fopen
#define EIGEN_MPL2_ONLY
#include <Eigen/Core>
#include <Eigen/Geometry>
#define TINYBVH_IMPLEMENTATION
#include "tiny_bvh.h"
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>

using namespace tinybvh;

static int failures = 0;
static uint32_t seed = 0x13579bd;
static float Rand() { seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5; return (seed >> 8) * (1.0f / 16777216.0f); }
static void Check( const bool ok, const char* what ) { printf( "%-64s %s\n", what, ok ? "ok" : "FAIL" ); if (!ok) failures++; }

// the user glue
static bvhvec3 ToBVH( const Eigen::Vector3f& v ) { return bvhvec3( v.x(), v.y(), v.z() ); }
static bvhmat4 ToBVH( const Eigen::Matrix4f& m )
{
	bvhmat4 r;
	Eigen::Map<Eigen::Matrix<float, 4, 4, Eigen::RowMajor>>( r.cell ) = m; // bvhmat4: 16 floats, row by row
	return r;
}

int main( int argc, char** argv )
{
	const char* fileName = argc > 1 ? argv[1] : "./testdata/cryteksponza.bin";
	FILE* f = fopen( fileName, "rb" );
	uint32_t triCount = 0;
	std::vector<bvhvec4> scene; // the default types
	if (f && fread( &triCount, 4, 1, f ) == 1 && triCount > 0)
	{
		scene.resize( (size_t)triCount * 3 );
		if (fread( scene.data(), 48, triCount, f ) != triCount) scene.clear();
	}
	if (f) fclose( f );
	if (scene.empty()) { printf( "could not read %s - FAILED\n", fileName ); return 1; }
	const Eigen::Index vertCount = (Eigen::Index)scene.size();
	// Eigen's usual vertex layout: one column per vertex, xyz only
	Eigen::Matrix3Xf P( 3, vertCount );
	for (Eigen::Index i = 0; i < vertCount; i++) P.col( i ) = Eigen::Vector3f( scene[i].x, scene[i].y, scene[i].z );
	// glue: a 4-row copy; its columns are bvhvec4s
	Eigen::Matrix4Xf V( 4, vertCount );
	V.topRows<3>() = P, V.row( 3 ).setZero();
	Check( sizeof( Eigen::Vector4f ) == sizeof( bvhvec4 ) && ((uintptr_t)V.data() & 15) == 0, "Matrix4Xf columns have bvhvec4's size and alignment" );
	// rays between random points of the scene box, and from outside it, made with Eigen
	const Eigen::Vector3f lo = P.rowwise().minCoeff(), hi = P.rowwise().maxCoeff(), ext = hi - lo;
	const uint32_t N = 200000;
	std::vector<Eigen::Vector3f> O( N ), D( N );
	for (uint32_t i = 0; i < N; i++)
	{
		const Eigen::Vector3f a = lo + ext.cwiseProduct( Eigen::Vector3f( Rand(), Rand(), Rand() ) );
		const Eigen::Vector3f b = lo + ext.cwiseProduct( Eigen::Vector3f( Rand(), Rand(), Rand() ) );
		O[i] = (i & 1) ? a : Eigen::Vector3f( (lo + hi) * 0.5f + Eigen::Vector3f( Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f ) * (2.0f * ext.norm()) );
		D[i] = (b - O[i]).normalized();
	}
	for (int hq = 0; hq < 2; hq++)
	{
		BVH bvh, ref;
		if (hq) bvh.BuildHQ( (const bvhvec4*)V.data(), triCount ), ref.BuildHQ( scene.data(), triCount );
		else bvh.Build( (const bvhvec4*)V.data(), triCount ), ref.Build( scene.data(), triCount );
		uint32_t hits = 0, differ = 0;
		for (uint32_t i = 0; i < N; i++)
		{
			Ray a( ToBVH( O[i] ), ToBVH( D[i] ) );
			Ray b( bvhvec3( O[i][0], O[i][1], O[i][2] ), bvhvec3( D[i][0], D[i][1], D[i][2] ) );
			bvh.Intersect( a ), ref.Intersect( b );
			hits += a.hit.t < BVH_FAR;
			differ += memcmp( &a.hit.t, &b.hit.t, 4 ) || memcmp( &a.hit.u, &b.hit.u, 4 ) || memcmp( &a.hit.v, &b.hit.v, 4 ) || a.hit.prim != b.hit.prim;
		}
		char what[96];
		snprintf( what, sizeof( what ), "%s: %u nodes vs %u, %u of %u rays hit, %u differ", hq ? "BuildHQ" : "Build", bvh.usedNodes, ref.usedNodes, hits, N, differ );
		Check( bvh.usedNodes == ref.usedNodes && hits > N / 4 && differ == 0, what );
	}
	// an Eigen affine transform as a bvhmat4: TinyBVH's transform of a point must match Eigen's
	const Eigen::Affine3f A = Eigen::Translation3f( 1.5f, -2, 30 ) * Eigen::AngleAxisf( 0.7f, Eigen::Vector3f( 1, 2, 3 ).normalized() ) * Eigen::Scaling( 2.0f );
	const bvhmat4 T = ToBVH( A.matrix() );
	float worst = 0;
	for (int i = 0; i < 1000; i++)
	{
		const Eigen::Vector3f p( Rand() * 100 - 50, Rand() * 100 - 50, Rand() * 100 - 50 ), e = A * p;
		const bvhvec3 t = tinybvh_transform_point( ToBVH( p ), T );
		worst = fmaxf( worst, fmaxf( fabsf( t.x - e.x() ), fmaxf( fabsf( t.y - e.y() ), fabsf( t.z - e.z() ) ) ) );
	}
	char what[96];
	snprintf( what, sizeof( what ), "Affine3f as bvhmat4: largest point difference %g", worst );
	Check( worst < 1e-3f, what );
	printf( failures ? "%d tests FAILED\n" : "all tests passed\n", failures );
	return failures ? 1 : 0;
}
