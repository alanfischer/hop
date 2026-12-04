#pragma once

// Hop — Standalone swept-collision physics library
// Extracted from the Toadlet Engine's hop module

#include <hop/fixed8.h>
#include <hop/fixed12.h>
#include <hop/fixed16.h>
#include <hop/fixed32.h>
#include <hop/fwd.h>
#include <hop/scalar_traits.h>

#include <hop/math/aa_box.h>
#include <hop/math/bounding.h>
#include <hop/math/capsule.h>
#include <hop/math/convex_solid.h>
#include <hop/math/intersect.h>
#include <hop/math/mixed.h>
#include <hop/math/support.h>
#include <hop/math/plane.h>
#include <hop/math/project.h>
#include <hop/math/segment.h>
#include <hop/math/sphere.h>
#include <hop/math/triangle.h>
#include <hop/math/vec3.h>

#include <hop/bvh.h>
#include <hop/bvh_manager.h>
#include <hop/collide.h>
#include <hop/collision.h>
#include <hop/constraint.h>
#include <hop/manager.h>
#include <hop/shape.h>
#include <hop/simulator.h>
#include <hop/solid.h>
#include <hop/trace_query.h>
#include <hop/traceable.h>
