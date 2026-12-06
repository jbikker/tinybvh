#!/bin/sh
# Compiles the Vulkan ray query shaders into SPIR-V: traverse_vk.comp into what benchmark/vulkan_rt.cpp embeds
# (traverse_vk_*.inc), and tiny_bvh_vk.comp into tiny_bvh_vk.h (between its SPIR-V markers, by tools/embed_spirv.py).
# Only needed after changing a shader; needs glslc (Vulkan SDK). vulkan1.2: ray queries need SPIR-V 1.4.
set -e
cd "$(dirname "$0")"
GLSLC=${VULKAN_SDK:+$VULKAN_SDK/bin/}glslc
$GLSLC --target-env=vulkan1.2 -O -mfmt=c traverse_vk.comp -o traverse_vk_nearest.inc
$GLSLC --target-env=vulkan1.2 -O -mfmt=c -DANY_HIT traverse_vk.comp -o traverse_vk_any.inc
$GLSLC --target-env=vulkan1.2 -O tiny_bvh_vk.comp -o tiny_bvh_vk.spv
python ../tools/embed_spirv.py tiny_bvh_vk.spv ../tiny_bvh_vk.h
rm tiny_bvh_vk.spv
echo compiled traverse_vk_nearest.inc, traverse_vk_any.inc and the SPIR-V in tiny_bvh_vk.h
