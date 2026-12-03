#pragma once

// The bounce scene, already built: scene_image.h's non-zero runs copied over zeros (see
// gen_scene_image.cpp). For the 6502 builds, where building it is ~6 KB of code that
// runs once; storage must hold zeros, as bss does at startup.
#include <stdint.h>

#include "bounce_scene.h"
#include "scene_image.h" // written by gen_scene_image.cpp

using built_scene = bounce::scene<bounce::demo_scalar>;
static_assert(scene_image_size == sizeof(built_scene), "scene_image.h is this build's scene");

inline built_scene & load_scene_image(uint8_t * storage) {
	const uint8_t * p = scene_image;
	uint8_t * d = storage;
	while (p != scene_image + sizeof scene_image) {
		d += *p++;
		for (uint8_t n = *p++; n; --n) *d++ = *p++;
	}
	return *reinterpret_cast<built_scene *>(storage);
}
