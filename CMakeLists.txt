cmake_minimum_required(VERSION 3.20)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

project(tiny_bvh LANGUAGES C CXX)

# Ninja: at most one compile per 1.5 GB of RAM, so a full parallel build does not run out of memory.
if (CMAKE_GENERATOR MATCHES "Ninja")
	cmake_host_system_information(RESULT TOTAL_MB QUERY TOTAL_PHYSICAL_MEMORY)
	math(EXPR COMPILE_JOBS "${TOTAL_MB} / 1536")
	if (COMPILE_JOBS LESS 1)
		set(COMPILE_JOBS 1)
	endif()
	set_property(GLOBAL APPEND PROPERTY JOB_POOLS compile=${COMPILE_JOBS})
	set(CMAKE_JOB_POOL_COMPILE compile)
endif()

if (APPLE)
	find_library(COCOA_LIBRARY Cocoa)
	find_library(OPENCL_LIBRARY OpenCL)
	if (OPENCL_LIBRARY) 
		set(OPENCL_FRAMEWORK "-framework OpenCL")
	endif()
elseif (UNIX AND NOT EMSCRIPTEN)
	find_package(X11)
elseif (EMSCRIPTEN)
	# To auto generate test pages
	set(CMAKE_EXECUTABLE_SUFFIX ".html")

	# Enable clang's Address Sanitizer for WASM
	option(enable_asan "Enable ASAN on the build (it'll slow down the app)" OFF)

	# Enable wasm SIMD instructions
	set(emcc_simd "fixed" CACHE STRING "SIMD type to use in the build (none, fixed, relaxed)")
	set_property(CACHE emcc_simd PROPERTY STRINGS none fixed relaxed)

	# Enable thread support for WASM (note that you need special http headers now https://emscripten.org/docs/porting/pthreads.html )
	option(emcc_threads "Enable Threads in WASM (note that means you need to change your http headers)" OFF)

	# Enable C/C++ main thread as a proxy thread to avoid blocking DOM/UI thread https://emscripten.org/docs/porting/pthreads.html
	option(emcc_proxy_main "Enable C/C++ main thread as a proxy thread to avoid blocking DOM/UI thread" ${emcc_threads})
endif()

enable_testing()

# Off: only the tests, examples_new and tiny_bvh_vk_minimal (the lab's compile recipe, fred-051); on: also the other
# examples_old targets, the benchmarks and tools/research
option(TINYBVH_LAB_EXTRAS "Also build examples_old, the benchmarks and tools/research" ON)

# CPU tests; the GPU and hardware-layout tests are not built here
set(cpu_tests double_test tlas_state_test axis_ray_test simd_reference_test capsule_test motion_test orient_test dobb_layout_test hair_test displaced_test batch_test pairs_test overlap_test closest_test sweep_test filter_test sbvh_test opmap_test vecmath_glm_test vecmath_eigen_test)
foreach (t ${cpu_tests}) # a test whose source is not in this checkout is skipped
	if (NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/tests/tiny_bvh_${t}.cpp)
		list(REMOVE_ITEM cpu_tests ${t})
	endif()
endforeach()
if (NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/external/glm/glm.hpp) # vector-library tests need their headers under external/
	list(REMOVE_ITEM cpu_tests vecmath_glm_test)
endif()
if (NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/external/eigen/Eigen/Core)
	list(REMOVE_ITEM cpu_tests vecmath_eigen_test)
endif()
set(cpu_targets minimal_tinybvh)
add_executable(minimal_tinybvh examples_new/minimal_tinybvh.cpp)
if (WIN32 OR APPLE OR (UNIX AND X11_FOUND AND NOT EMSCRIPTEN)) # these examples open a window (fenster)
	find_package(Threads REQUIRED)
	foreach (t minimal_render minimal_subdiv)
		add_executable(${t} examples_new/${t}.cpp)
		list(APPEND cpu_targets ${t})
		target_link_libraries(${t} PRIVATE Threads::Threads)
	if (WIN32)
			set_target_properties(${t} PROPERTIES WIN32_EXECUTABLE ON) # fenster app uses WinMain
	elseif (APPLE)
			target_link_libraries(${t} PRIVATE ${COCOA_LIBRARY})
	else()
			target_link_libraries(${t} PRIVATE X11::X11)
	endif()
	endforeach()
endif()
set(own_targets ${cpu_targets}) # targets that get the warning flags at the end; research targets do not
if (TINYBVH_LAB_EXTRAS)
	include(${CMAKE_CURRENT_LIST_DIR}/tools/research/research.cmake OPTIONAL) # extra targets, where present; adds to cpu_targets
endif()
foreach (t ${cpu_tests})
	add_executable(tiny_bvh_${t} tests/tiny_bvh_${t}.cpp)
	list(APPEND cpu_targets tiny_bvh_${t})
	list(APPEND own_targets tiny_bvh_${t})
endforeach()
if (TARGET tiny_bvh_vecmath_eigen_test) # Eigen as a system header: its own warnings are not ours
	target_include_directories(tiny_bvh_vecmath_eigen_test SYSTEM PRIVATE ${CMAKE_CURRENT_LIST_DIR}/external/eigen)
endif()

if (MSVC)
	set(common_cxx_flags /arch:AVX2)
else()
	# Produce debug symbols and set optimization level
	set(common_cxx_flags
		$<$<OR:$<CONFIG:RelWithDebInfo>,$<CONFIG:Debug>>:-g> $<$<OR:$<CONFIG:RelWithDebInfo>,$<CONFIG:Release>>:-O3>
	)

	set(common_link_flags
		$<$<OR:$<CONFIG:RelWithDebInfo>,$<CONFIG:Debug>>:-g>
	)

	if (NOT EMSCRIPTEN)
		# EMSCRIPTEN doesn't know about archs
		set(common_cxx_flags
			${common_cxx_flags} -march=native
		)
	else()
		# EMSCRIPTEN flags:
		# -sALLOW_MEMORY_GROWTH (allow runtime allocations) (for some reason cmake passes this as a linker flag when in theory it's a compiler one)
		set(common_link_flags ${common_link_flags} -sALLOW_MEMORY_GROWTH=1)

		# -fsanitize=address (enable ASAN)
		# More at https://emscripten.org/docs/debugging/Sanitizers.html#address-sanitizer 
		if (enable_asan) 
			set(common_cxx_flags ${common_cxx_flags} -fsanitize=address)
			set(common_link_flags ${common_link_flags} -fsanitize=address)
		endif()

		# Enable SIMD instructions and AVX intrinsics
		string(TOLOWER "${emcc_simd}" emcc_simd_lower)
		if (emcc_simd_lower STREQUAL fixed)
			# Supported by all browsers https://webassembly.org/features/
			set(common_cxx_flags ${common_cxx_flags} -msimd128 -mavx)
		elseif (emcc_simd_lower STREQUAL relaxed)
			# Supported some browsers https://webassembly.org/features/
			set(common_cxx_flags ${common_cxx_flags} -mrelaxed-simd -mavx)
		endif()

	endif()

	# No openmp support in default compiler
	# set(tiny_bvh_speedtest_cxx_flags ${common_cxx_flags})
	# set(tiny_bvh_speedtest_link_flags ${common_link_flags})

	if (NOT APPLE AND NOT EMSCRIPTEN)
	 	# set(tiny_bvh_speedtest_cxx_flags ${tiny_bvh_speedtest_cxx_flags})
	  	# set(tiny_bvh_speedtest_link_flags ${tiny_bvh_speedtest_link_flags})
	 	# target_link_libraries(tiny_bvh_speedtest ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/lib/OpenCL.lib)
	elseif (EMSCRIPTEN)
	 	# Embed Sponza into the wasm to load it (in theory there are other methods, but this is the simplest)
		# See https://emscripten.org/docs/porting/files/packaging_files.html#modifying-file-locations-in-the-virtual-file-system
		# set(tiny_bvh_speedtest_link_flags ${tiny_bvh_speedtest_link_flags} --preload-file "${CMAKE_CURRENT_LIST_DIR}/testdata@/testdata")

		if (emcc_threads)
			# set(tiny_bvh_speedtest_cxx_flags ${tiny_bvh_speedtest_cxx_flags} -pthread)
			# set(tiny_bvh_speedtest_link_flags ${tiny_bvh_speedtest_link_flags} -pthread -sUSE_PTHREADS=1 -sPTHREAD_POOL_SIZE=navigator.hardwareConcurrency)

			if (FALSE)
				# From:
				#	- https://github.com/llvm/llvm-project/pull/95169 
				#	- https://github.com/llvm/llvm-project/pull/71297 
				#	- https://reviews.llvm.org/D142593?id=492403
				# llvm's and clang's OpenMP has been ported to WASM around August 2024
				# Sadly emcc's clang doesn't include a copy of the lib
				# So you would need to do compile it yourself https://github.com/abrown/wasm-openmp-examples/blob/main/emscripten.sh
				# Then link it here
				# set(tiny_bvh_speedtest_cxx_flags ${tiny_bvh_speedtest_cxx_flags} -fopenmp)
				# set(tiny_bvh_speedtest_link_flags ${tiny_bvh_speedtest_link_flags} -fopenmp)
			endif()

			if (emcc_proxy_main)
			#	set(tiny_bvh_speedtest_link_flags ${tiny_bvh_speedtest_link_flags} -sPROXY_TO_PTHREAD=1)
			endif()
		endif()
	elseif (APPLE)
		# target_link_libraries(tiny_bvh_speedtest ${COCOA_LIBRARY} ${OPENCL_FRAMEWORK})
	endif()
	# target_compile_options(tiny_bvh_speedtest PRIVATE ${tiny_bvh_speedtest_cxx_flags})
	# target_link_options(tiny_bvh_speedtest PRIVATE ${tiny_bvh_speedtest_link_flags})

endif()

foreach (t ${cpu_targets})
	target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR})
	target_compile_options(${t} PRIVATE ${common_cxx_flags})
	target_link_options(${t} PRIVATE ${common_link_flags})
endforeach()

if (NOT APPLE AND NOT EMSCRIPTEN)
	option(build_amd_hw_examples "Build the AMD hardware ray tracing examples" OFF)
	if (build_amd_hw_examples)
		foreach (t tiny_bvh_minimal_amd_hwrt tiny_bvh_amd_hwrt)
			add_executable(${t} examples_old/${t}.cpp)
			target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR})
			target_compile_options(${t} PRIVATE ${common_cxx_flags})
			target_link_options(${t} PRIVATE ${common_link_flags})
			if (UNIX)
				find_package(OpenCL REQUIRED)
				target_link_libraries(${t} OpenCL::OpenCL)
			elseif (WIN32)
				target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/inc)
				target_link_libraries(${t} ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/lib/OpenCL.lib)
				target_link_directories(${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/external) # resolves the relative pragma lib in tiny_ocl.h
			endif()
		endforeach()
		if (UNIX)
			target_link_libraries(tiny_bvh_amd_hwrt X11::X11)
		endif()
		set_target_properties(tiny_bvh_amd_hwrt PROPERTIES WIN32_EXECUTABLE ON) # fenster app uses WinMain
	endif()
endif()

# tiny_bvh_benchmark on Linux (tom-001); Windows builds it from vcproj/tiny_bvh_benchmark.vcxproj, unchanged.
# Built only where Embree 4 and an OpenCL ICD loader are present (Embree as in ruben-002's cpu_baseline). OpenCL uses
# the vendored headers (copied to a CL/ folder) and the system loader (rusticl on fastcpu). VULKAN_RT loads libvulkan.so.1 at run time; without
# the loader the layout is compiled out.
set(embree_linux $ENV{HOME}/opt/embree-4.4.1)
if (TINYBVH_LAB_EXTRAS AND UNIX AND NOT APPLE AND NOT EMSCRIPTEN AND EXISTS ${embree_linux}/lib64/libembree4.so.4)
	find_library(opencl_loader NAMES OpenCL libOpenCL.so.1)
	find_library(vulkan_loader NAMES vulkan libvulkan.so.1)
	find_package(Threads)
	if (opencl_loader AND Threads_FOUND)
		add_executable(tiny_bvh_benchmark tiny_bvh_benchmark.cpp benchmark/acc_struc.cpp benchmark/experiment.cpp benchmark/primitive_set.cpp
			benchmark/ray_distribution.cpp benchmark/tiny_bvh.cpp benchmark/tools.cpp benchmark/vulkan_rt.cpp)
		# tiny_ocl.h includes <CL/cl.h> on Linux; the vendored headers are flat, so give them a CL/ folder in the build tree
		file(COPY ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/inc/ DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/opencl_inc/CL)
		target_include_directories(tiny_bvh_benchmark PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/benchmark)
		target_include_directories(tiny_bvh_benchmark SYSTEM PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/opencl_inc
			${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/inc ${CMAKE_CURRENT_LIST_DIR}/external/madmann91 ${embree_linux}/include)
		target_link_libraries(tiny_bvh_benchmark PRIVATE ${embree_linux}/lib64/libembree4.so.4 ${opencl_loader} Threads::Threads ${CMAKE_DL_LIBS})
		set_target_properties(tiny_bvh_benchmark PROPERTIES BUILD_RPATH ${embree_linux}/lib64)
		if (NOT vulkan_loader)
			target_compile_definitions(tiny_bvh_benchmark PRIVATE BENCHMARK_NO_VULKAN)
		endif()
		target_compile_options(tiny_bvh_benchmark PRIVATE ${common_cxx_flags})
		target_link_options(tiny_bvh_benchmark PRIVATE ${common_link_flags})
	endif()
endif()

# VoxelSet BLASses in kernels/tlasblas.cl (tom-005), headless; Linux only, where it reads the voxel files through gzip.
# Windows builds it from vcproj/tiny_bvh_voxel_gpu.vcxproj, which links the vendored zlib.
if (TINYBVH_LAB_EXTRAS AND UNIX AND NOT APPLE AND NOT EMSCRIPTEN AND EXISTS ${CMAKE_CURRENT_LIST_DIR}/examples_old/tiny_bvh_voxel_gpu.cpp)
	find_library(voxel_gpu_opencl NAMES OpenCL libOpenCL.so.1)
	find_package(Threads)
	if (voxel_gpu_opencl AND Threads_FOUND)
		add_executable(tiny_bvh_voxel_gpu examples_old/tiny_bvh_voxel_gpu.cpp)
		file(COPY ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/inc/ DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/opencl_inc/CL)
		target_include_directories(tiny_bvh_voxel_gpu PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_BINARY_DIR}/opencl_inc
			${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/inc)
		target_link_libraries(tiny_bvh_voxel_gpu PRIVATE ${voxel_gpu_opencl} Threads::Threads)
		target_compile_options(tiny_bvh_voxel_gpu PRIVATE ${common_cxx_flags})
		target_link_options(tiny_bvh_voxel_gpu PRIVATE ${common_link_flags})
	endif()
endif()

# C API test
add_executable(tiny_bvh_c_test tests/test_tiny_bvh_c.c tiny_bvh_c.cpp)
target_include_directories(tiny_bvh_c_test PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_compile_options(tiny_bvh_c_test PRIVATE ${common_cxx_flags})
target_link_options(tiny_bvh_c_test PRIVATE ${common_link_flags})
add_test(NAME "tests/tiny_bvh_c_test" COMMAND tiny_bvh_c_test)

# CPU baseline against Embree 4; built only where its source and Embree are present: vendored on Windows, ~/opt/embree-4.4.1 on Linux
set(embree_linux $ENV{HOME}/opt/embree-4.4.1)
if (NOT TINYBVH_LAB_EXTRAS OR NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/benchmark/cpu_baseline.cpp)
	# not wanted, or not in this checkout
elseif (WIN32 AND EXISTS ${CMAKE_CURRENT_LIST_DIR}/external/embree/lib/embree4.lib)
	add_executable(cpu_baseline benchmark/cpu_baseline.cpp)
	target_include_directories(cpu_baseline PRIVATE ${CMAKE_CURRENT_LIST_DIR})
	target_include_directories(cpu_baseline SYSTEM PRIVATE ${CMAKE_CURRENT_LIST_DIR}/external/embree/include)
	target_link_libraries(cpu_baseline PRIVATE ${CMAKE_CURRENT_LIST_DIR}/external/embree/lib/embree4.lib)
elseif (UNIX AND NOT APPLE AND NOT EMSCRIPTEN AND EXISTS ${embree_linux}/lib64/libembree4.so.4)
	add_executable(cpu_baseline benchmark/cpu_baseline.cpp)
	target_include_directories(cpu_baseline PRIVATE ${CMAKE_CURRENT_LIST_DIR})
	target_include_directories(cpu_baseline SYSTEM PRIVATE ${embree_linux}/include)
	target_link_libraries(cpu_baseline PRIVATE ${embree_linux}/lib64/libembree4.so.4)
	set_target_properties(cpu_baseline PROPERTIES BUILD_RPATH ${embree_linux}/lib64)
endif()
if (TARGET cpu_baseline)
	target_compile_options(cpu_baseline PRIVATE ${common_cxx_flags})
	target_link_options(cpu_baseline PRIVATE ${common_link_flags})
endif()

# OpenCL tests (fred-011): built where an OpenCL loader is found (the vendored one on Windows); they skip without a device
set(gpu_tests hair_gpu_test displaced_gpu_test ocl_test cwbvh_shared_test)
if (WIN32)
	set(gpu_test_opencl ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/lib/OpenCL.lib)
elseif (UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
	find_library(gpu_test_opencl NAMES OpenCL libOpenCL.so.1)
	find_package(Threads)
endif()
if (NOT gpu_test_opencl)
	set(gpu_tests "")
endif()
foreach (t ${gpu_tests})
	add_executable(tiny_bvh_${t} tests/tiny_bvh_${t}.cpp)
	target_include_directories(tiny_bvh_${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/inc)
	target_compile_options(tiny_bvh_${t} PRIVATE ${common_cxx_flags})
	target_link_options(tiny_bvh_${t} PRIVATE ${common_link_flags})
	if (WIN32)
		target_link_libraries(tiny_bvh_${t} ${gpu_test_opencl})
		if (MSVC) # without an OpenCL runtime the test starts, and skips (InitCL returns false)
			target_link_options(tiny_bvh_${t} PRIVATE /DELAYLOAD:OpenCL.dll)
			target_link_libraries(tiny_bvh_${t} delayimp)
		endif()
		target_link_directories(tiny_bvh_${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/external) # the relative pragma lib in tiny_ocl.h
	else()
		# tiny_ocl.h includes <CL/cl.h>; the vendored headers are flat, so give them a CL/ folder in the build tree
		file(COPY ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/inc/ DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/opencl_inc/CL)
		target_include_directories(tiny_bvh_${t} PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/opencl_inc)
		target_link_libraries(tiny_bvh_${t} ${gpu_test_opencl} Threads::Threads)
	endif()
	add_test(NAME "tests/tiny_bvh_${t}" COMMAND tiny_bvh_${t} WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR})
endforeach()
# OpenCL examples with a window (fenster): where an OpenCL loader is found and a window can open
if (gpu_test_opencl AND (WIN32 OR (UNIX AND X11_FOUND AND NOT APPLE AND NOT EMSCRIPTEN)))
	foreach (t minimal_subdiv_gpu)
		add_executable(${t} examples_new/${t}.cpp)
		list(APPEND own_targets ${t})
		target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/inc)
		target_compile_options(${t} PRIVATE ${common_cxx_flags})
		target_link_options(${t} PRIVATE ${common_link_flags})
		if (WIN32)
			set_target_properties(${t} PROPERTIES WIN32_EXECUTABLE ON) # fenster app uses WinMain
			target_link_libraries(${t} PRIVATE ${gpu_test_opencl})
			target_link_directories(${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/external) # the relative pragma lib in tiny_ocl.h
		else()
			file(COPY ${CMAKE_CURRENT_LIST_DIR}/external/OpenCL/inc/ DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/opencl_inc/CL)
			target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/opencl_inc)
			target_link_libraries(${t} PRIVATE ${gpu_test_opencl} Threads::Threads X11::X11)
		endif()
	endforeach()
endif()

# Hardware ray tracing through Vulkan (tiny_bvh_vk.h): the programs open the Vulkan loader at run time, so building needs
# no SDK and no library. Without a GPU with ray queries they exit with 77, which ctest reports as skipped.
if (NOT APPLE AND NOT EMSCRIPTEN AND CMAKE_SIZEOF_VOID_P EQUAL 8)
	add_executable(tiny_bvh_vk_minimal examples_old/tiny_bvh_vk_minimal.cpp) # kept in the small set: a ctest example
	add_executable(tiny_bvh_vk_test tests/tiny_bvh_vk_test.cpp)
	foreach (t tiny_bvh_vk_minimal tiny_bvh_vk_test)
		target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR})
		target_compile_options(${t} PRIVATE ${common_cxx_flags})
		target_link_options(${t} PRIVATE ${common_link_flags})
		target_link_libraries(${t} ${CMAKE_DL_LIBS})
	endforeach()
	add_test(NAME "examples/tiny_bvh_vk_minimal" COMMAND tiny_bvh_vk_minimal ${CMAKE_CURRENT_BINARY_DIR}/tiny_bvh_vk_minimal.ppm
		WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR})
	add_test(NAME "tests/tiny_bvh_vk_test" COMMAND tiny_bvh_vk_test WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR})
	set_tests_properties("examples/tiny_bvh_vk_minimal" "tests/tiny_bvh_vk_test" PROPERTIES SKIP_RETURN_CODE 77)
endif()

add_test(NAME "examples/minimal_tinybvh" COMMAND minimal_tinybvh)
foreach (t ${cpu_tests})
	add_test(NAME "tests/tiny_bvh_${t}" COMMAND tiny_bvh_${t} WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR})
endforeach()

# Warnings on for our own targets (fred-013); TINYBVH_WERROR=ON (lab regress) turns them into errors.
option(TINYBVH_WERROR "Treat warnings as errors in the library's own targets" OFF)
if (MSVC)
	set(warn_flags /W4 $<$<BOOL:${TINYBVH_WERROR}>:/WX>)
else()
	set(warn_flags -Wall -Wextra $<$<BOOL:${TINYBVH_WERROR}>:-Werror>)
endif()
foreach (t ${own_targets} tiny_bvh_c_test cpu_baseline tiny_bvh_benchmark tiny_bvh_voxel_gpu tiny_bvh_minimal_amd_hwrt tiny_bvh_amd_hwrt tiny_bvh_vk_minimal tiny_bvh_vk_test)
	if (TARGET ${t})
		target_compile_options(${t} PRIVATE ${warn_flags})
	endif()
endforeach()
foreach (t ${gpu_tests})
	target_compile_options(tiny_bvh_${t} PRIVATE ${warn_flags})
endforeach()
