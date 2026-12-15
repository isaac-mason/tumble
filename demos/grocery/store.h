#pragma once

#include <vector>

#include "layout.h"
#include "products.h"
#include "shopper.h"

constexpr int steps_per_second = 60;
constexpr float STEP = 1.0f / steps_per_second;

struct Store {
    struct Object {
        tumble::BodyId body;
        Instance instance;
        bool product = false;
    };
    struct Fixture {
        tumble::BodyId body;
        size_t first;
        tumble::Float3 half_size;
        size_t stock_begin = 0, stock_end = 0;
        bool tip_on_impact = false;
    };
    struct BodyView {
        Mesh mesh;
        uint32_t next_hit;
        enum Stock { OTHER, LOOSE, PACKED } stock;
    };

    tumble::World &world;
    uint32_t moving, fixed;
    Products goods;
    std::vector<Object> objects;
    std::vector<Fixture> fixtures;
    static constexpr size_t display_count = 2;
    std::vector<tumble::BodyId> displays[display_count];
    tumble::BodyId ceiling, doors[2];
    float opening = layout::door_travel;

    tumble::BodyId trolley;
    Shopper shopper;
    tumble::Ref<tumble::Shape> attached_shape, empty_shape;
    tumble::MassProperties pushed_mass;
    struct Grocery {
        tumble::BodyId body;
        tumble::ConstraintId joint;
    };
    std::vector<Grocery> cargo;
    tumble::Vec3f approach{};
    float approach_speed = 0;
    bool sliding = false;

    std::vector<BodyView> views;
    Impacts impacts{};
    uint32_t tick = 0;

    Store(tumble::World &world, uint32_t moving, uint32_t fixed);
    void move(unsigned keys);
    void push(unsigned keys);
    void coast(unsigned keys);
    void finish_move(float impact);
    void walk_back(unsigned keys);
    void set_rolling(bool rolling);
    void spill_groceries();
    void collect_groceries();
    void reset_trolley();
    void slide_doors(bool reset);
    void collapse_displays();
    void tip_rack(tumble::BodyId body);
    float record_impacts();
    void snapshot(Frame &frame) const;
    void snapshot_trolley(Frame &frame) const;

    void create_trolley();
    void build_shell();
    void interior();
    void aisles();
    void promotions();
    void entrance();
    void checkout_lanes();
    void self_checkouts();
    void service_desk();
    void produce();
    void misting_station();
    void bakery();
    void fresh_counters();
    void shelving(tumble::Float3 p, const layout::Shelving &shelf);
    void chilled();
    void freezers();
    void stockroom_doors();
    void stockroom();
    void pallet_truck();
    void cart(float x, float z);
    void pallet(float x, float y, float z);

    void flowers(float side);
    void bin_details();
    void hang_sign(tumble::BodyId body, float x);
    void rack_details(uint32_t color);
    void marquee(tumble::Float3 center, float width, float yaw, const char *name, uint32_t color);
    void rotate_group(size_t first, tumble::Float3 center, tumble::Quatf rotation);
    void partition(tumble::Float3 p, tumble::Float3 size, uint32_t color);
    void stand(tumble::Float3 position, const layout::Stand &stand);
    void trim(layout::Part part);
    void stocked();
    tumble::BodyId put(Product &item, float x, float bottom, float z, uint32_t color);
    static tumble::Ref<tumble::Shape> block(tumble::Float3 size);
    void checkout_details();
    void register_details();
    void sign_details(int number, const char *name);
    void attach(tumble::BodyId body, size_t begin);
    void text(float x, float y, float z, float step, const char *word, uint32_t color);
    void panel(tumble::Float3 p, float width, float height, uint32_t color);
    void decorate(tumble::Float3 p, tumble::Float3 size, uint32_t color, Mesh mesh = CUBE);

    tumble::BodyId fixed_box(tumble::Float3 position, tumble::Float3 size);
    tumble::BodyId spawn(tumble::Shape *shape, tumble::Float3 p, float mass,
                         tumble::MotionQuality quality = tumble::MotionQuality::LINEAR_CAST);
    tumble::BodyId prop(tumble::Shape *shape, tumble::Float3 p, tumble::Float3 size, uint32_t color, Mesh mesh, float mass);
};
