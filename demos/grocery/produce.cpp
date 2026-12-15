#include "store.h"

using namespace tumble;
using namespace layout;

static constexpr Float3 tray_position{0, 1.41f, 0}, tray_size{4, .22f, 3};
static const Vec3f tray_center = vec3f::load(tray_position);
static const Quatf tray_tilt = quatf::set_axis_angle(vec3f::axis_x(), .15f);

static Ref<Shape> bin_shape() {
    auto tray = Store::block(tray_size);
    auto rail = Store::block({4, .55f, .12f});
    auto edge = Store::block({.12f, .55f, 2.76f});
    auto base = Store::block({3.67f, 1.1f, 2.65f});
    auto rim = [&](Float3 offset, Shape *shape) {
        Vec3f position = vec3f::add(tray_center, vec3f::transform_quat(vec3f::load(offset), tray_tilt));
        return CompoundShapeSettings::Child{.position = position, .quaternion = tray_tilt, .shape = shape};
    };
    const CompoundShapeSettings::Child parts[] = {
        {.position = vec3f::make(0, .55f, 0), .quaternion = quatf::identity(), .shape = base},
        {.position = tray_center, .quaternion = tray_tilt, .shape = tray},
        rim({0, .24f, -1.44f}, rail),
        rim({0, .24f, 1.44f}, rail),
        rim({-1.94f, .24f, 0}, edge),
        rim({1.94f, .24f, 0}, edge),
    };
    return compound::create({.children = parts, .num_children = std::size(parts)});
}

void Store::bin_details() {
    decorate({0, .58f, 0}, {3.67f, 1.16f, 2.65f}, wood);
    for (int row = 0; row < 3; row++)
        decorate({0, .24f + .36f * row, 0}, {3.72f, .26f, 2.69f}, pine);
    size_t top = objects.size();
    decorate({}, tray_size, wood);
    for (float s : {-1.f, 1.f}) {
        decorate({0, .3125f, s * 1.44f}, {4, .405f, .12f}, pine);
        decorate({s * 1.94f, .3125f, 0}, {.12f, .405f, 2.76f}, pine);
    }
    panel({0, .25f, 1.53f}, 1.4f, .5f, navy);
    text(0, .25f, 1.56f, .054f, "1.99", cream);
    rotate_group(top, tray_position, tray_tilt);
}

void Store::produce() {
    struct Bin {
        Product &product;
        float spacing;
        uint32_t color;
    };
    constexpr uint32_t leaf = 0x77be37;
    const Bin bins[] = {
        {.product = goods.apples, .spacing = .46f, .color = red},
        {.product = goods.oranges, .spacing = .46f, .color = leaf},
        {.product = goods.bananas, .spacing = .58f, .color = leaf},
        {.product = goods.melons, .spacing = .72f, .color = leaf},
        {.product = goods.pumpkins, .spacing = .65f, .color = leaf},
        {.product = goods.carrots, .spacing = .33f, .color = leaf},
        {.product = goods.lettuce, .spacing = .56f, .color = leaf},
        {.product = goods.avocados, .spacing = .4f, .color = 0x458334},
    };
    const auto bin = bin_shape();
    for (int i = 0; i < int(std::size(bins)); ++i) {
        const auto &contents = bins[i];
        float x = -11.5f - 7.8f * (i % 4), z = i < 4 ? 26.7f : 34;
        auto yaw = quatf::set_axis_angle(vec3f::axis_y(), i % 2 ? .29f : -.29f);
        BodyId body = spawn(bin, {x, 0, z}, 48, MotionQuality::DISCRETE);
        rigid_body::set_quaternion(world, body, yaw, false);
        size_t first = objects.size();
        bin_details();
        attach(body, first);
        size_t stock = objects.size();
        int columns = int(3.72f / contents.spacing), rows = int(2.72f / contents.spacing);
        for (int a = 0; a < columns; a++)
            for (int b = 0; b < rows; b++) {
                Vec3f offset = vec3f::make((a - (columns - 1) * .5f) * contents.spacing,
                                           .114f + contents.product.size.y * .5f, (b - (rows - 1) * .5f) * contents.spacing);
                Float3 pos;
                vec3f::store(pos,
                             vec3f::transform_quat(vec3f::add(tray_center, vec3f::transform_quat(offset, tray_tilt)), yaw));
                BodyId fruit =
                    put(contents.product, x + pos.x, pos.y - contents.product.size.y * .5f, z + pos.z, contents.color);
                rigid_body::set_quaternion(world, fruit, quatf::multiply(yaw, tray_tilt), false);
            }
        fixtures.push_back(
            {.body = body, .first = first, .half_size = {2, .9f, 1.5f}, .stock_begin = stock, .stock_end = objects.size()});
    }
}

void Store::misting_station() {
    for (int j = 0; j < 4; j++) {
        float z = 21 + j * 5;
        stand({-45, .91f, z}, misting_rack);
        trim({.center = {-1.08f, 2.025f, 0}, .size = {.23f, 2.23f, 4.82f}, .color = teal});
        trim({.center = {0, 3.25f, 0}, .size = {2.42f, .22f, 4.9f}, .color = cream});
        for (int k = -2; k <= 2; k++) {
            trim({.center = {.5f, 3.08f, k * .95f}, .size = {.21f, .28f, .21f}, .color = glass});
            for (int d = 0; d < 4; d++)
                trim({.center = {.5f + d * .08f, 2.82f - d * .28f, k * .95f + d * .044f},
                      .size = {.065f, .1f, .065f},
                      .color = ice,
                      .mesh = EGG});
        }
        for (int a = 0; a < 3; a++)
            for (int b = -4; b <= 4; b++)
                put(j % 2 ? goods.lettuce : goods.apples, -45.5f + a * .58f, 1.82f, z + b * .54f, red);
        stocked();
    }
    stand({-39, .85f, 31}, weighing_scale);
    constexpr Part scale_parts[] = {
        {.center = {0, 1, 0}, .size = {1.38f, .34f, 1.38f}, .color = cream},
        {.center = {0, 1.525f, -.59f}, .size = {.1f, .71f, .12f}, .color = navy},
        {.center = {0, 2.24f, -.61f}, .size = {1.38f, .72f, .16f}, .color = navy},
        {.center = {0, 2.24f, -.51f}, .size = {1.21f, .52f, .08f}, .color = 0x5ae3a4},
    };
    for (const Part &part : scale_parts)
        trim(part);
    size_t digits = objects.size();
    text(0, 2.24f, -.45f, .052f, "0.00", navy);
    attach(fixtures.back().body, digits);
    trim({.center = {0, 1.23f, 0}, .size = {1.17f, .16f, 1.17f}, .color = 0x9ca9bd});
}
