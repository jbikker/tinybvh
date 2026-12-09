#pragma once

// tom-018: one summary for every timing the benchmark reports: the median (p50) and the interquartile range (p25-p75)
// of the individual runs, with the run count. Percentiles interpolate linearly between order statistics.

#include <vector>
#include <algorithm>
#include <cstdio>

namespace tinybvh
{

struct Spread
{
	double p50 = 0, p25 = 0, p75 = 0;
	int n = 0;
};

inline Spread Summarize( std::vector<double> v )
{
	Spread s;
	s.n = (int)v.size();
	if (v.empty()) return s;
	std::sort( v.begin(), v.end() );
	auto at = [&]( const double q ) {
		const double x = q * (v.size() - 1);
		const size_t i = (size_t)x;
		return i + 1 < v.size() ? v[i] + (v[i + 1] - v[i]) * (x - i) : v[i];
	};
	s.p50 = at( 0.5 ), s.p25 = at( 0.25 ), s.p75 = at( 0.75 );
	return s;
}

// rates from durations: the percentiles of work / seconds over the runs
inline Spread Rates( const std::vector<double>& seconds, const double work )
{
	std::vector<double> r;
	for (const double s : seconds) r.push_back( s > 0 ? work / s : 0 );
	return Summarize( r );
}

// "123.45 [IQR 120.00-125.00; 50 runs]", the values divided by 'unit'
inline const char* SpreadText( const Spread& s, const double unit, const char* suffix = "" )
{
	static char buf[4][128];
	static int k = 0;
	char* b = buf[k++ & 3];
	const int d = s.p50 / unit < 1 ? 3 : 2; // three decimals below 1 (sub-millisecond GPU builds)
	snprintf( b, 128, "%.*f%s [IQR %.*f-%.*f; %i runs]", d, s.p50 / unit, suffix, d, s.p25 / unit, d, s.p75 / unit, s.n );
	return b;
}

} // namespace tinybvh

// EOF
