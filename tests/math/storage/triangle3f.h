#pragma once

#include "math/storage/box3f.h"

TUMBLE_NAMESPACE_BEGIN

namespace triangle3f {

inline Box3f &bounds(Box3f &out, const Float3 &a, const Float3 &b, const Float3 &c) {
    Box3f box = box3f::create();
    if (a.x == a.x) box.min.x = box.max.x = a.x;
    if (a.y == a.y) box.min.y = box.max.y = a.y;
    if (a.z == a.z) box.min.z = box.max.z = a.z;
    box3f::expand_by_point(box, box, b);
    return box3f::expand_by_point(out, box, c);
}

}  // namespace triangle3f

TUMBLE_NAMESPACE_END
