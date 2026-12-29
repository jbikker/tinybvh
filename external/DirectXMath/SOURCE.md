# DirectXMath for non-Windows builds of tests/tiny_bvh_vecmath_directxmath_test.cpp (tom-024)

Downloaded 2026-12-09 with the lead's yes. Windows builds use the Windows SDK's DirectXMath instead.

| file | source | bytes | git blob sha |
|---|---|---|---|
| DirectXMath.h, DirectXMathConvert.inl, DirectXMathMatrix.inl, DirectXMathMisc.inl, DirectXMathVector.inl | https://github.com/microsoft/DirectXMath, tag jun2026 (commit 93e6399d6d15e1e57f80b5cea04d5a8eb892d693), Inc/ | 131354, 80394, 118646, 79949, 535433 | bc7451fc, e3a6bdc6, 5e96a331, d7981043, 20bbab1d |
| LICENSE | same tag, MIT | 1141 | 9e841e7a |
| sal.h | https://github.com/dotnet/runtime, commit 5c4e2a301ec1dd8ef75a3ba98e5be1ff2cea0130, src/coreclr/pal/inc/rt/sal.h (the DirectXMath README's source for non-Windows sal.h) | 209062 | 9d461e80 |
| LICENSE.sal.TXT | dotnet/runtime LICENSE.TXT at the same commit, MIT | 1116 | 984713a4 |

GCC: include the system headers (including the ones tiny_bvh.h uses, such as `<chrono>`) before DirectXMath.h; sal.h's macros break libstdc++ headers included after it.
