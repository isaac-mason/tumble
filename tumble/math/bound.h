#pragma once

// the math functions bound to js, storage in and out: each loads, runs the register function and stores. included by
// the bindings alone, so nothing else sees storage-typed overloads.

#include "tumble/config.h"
#include "tumble/math/mat4f.h"
#include "tumble/math/quatf.h"
#include "tumble/math/vec3f.h"

TUMBLE_NAMESPACE_BEGIN

namespace vec3f {

inline Float3 &transform_quat(Float3 &out, const Float3 &a, const Float4 &q) { return store(out, transform_quat(load(a), quatf::load(q))); }

}  // namespace vec3f

namespace mat4f {

inline Float3 &transform_point3(Float3 &out, const Float4x4 &m, const Float3 &a) { return vec3f::store(out, transform_point3(load(m), vec3f::load(a))); }

inline Float3 &project_point3(Float3 &out, const Float4x4 &m, const Float3 &a) { return vec3f::store(out, project_point3(load(m), vec3f::load(a))); }

inline Float4 &decompose(Float4 &out_rotation, Float3 &out_translation, Float3 &out_scale, const Float4x4 &mat) {
    Vec3f translation, scale;
    const Quatf rotation = decompose(translation, scale, load(mat));
    vec3f::store(out_translation, translation);
    vec3f::store(out_scale, scale);
    return quatf::store(out_rotation, rotation);
}

}  // namespace mat4f

TUMBLE_NAMESPACE_END
