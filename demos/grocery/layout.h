#pragma once

#include "simulation.h"

namespace layout {
constexpr float WALL = 47;
constexpr float ENTRY = 37;
constexpr float SIGN_ROW = 17.5f;

constexpr float span = 2 * WALL;
constexpr float ceiling_height = 10;
constexpr float door_travel = 4.05f;
constexpr float quarter = 1.5707963f;
constexpr float pallet_height = .32f;
constexpr tumble::Float3 checkout_size{2, 1.5f, 5};
constexpr tumble::Float3 sign_size{3.6f, 2.15f, .18f};
constexpr tumble::Float3 board_size{1.2f, .09f, 5.7f};
constexpr int shelf_levels = 5;
constexpr float shelf_pitch = .73f;
constexpr float bottom_shelf = .21f;

constexpr uint32_t teal = 0x218c92, ice = 0xbfeeff, glass = 0x76c5df, wood = 0xad6235, pine = 0xe9aa60;
constexpr uint32_t navy = 0x203458, cream = 0xfff7d2, red = 0xf43f46, yellow = 0xffca35;

struct Part {
    tumble::Float3 center, size;
    uint32_t color;
    Mesh mesh = CUBE;
};

struct Stand {
    tumble::Float3 size;
    uint32_t color;
    float kg;
    float yaw = 0;
};
constexpr Stand flower_pot{.size = {1.12f, 1.06f, 1.12f}, .color = teal, .kg = 13};
constexpr Stand cart_rail{.size = {.19f, .88f, 5.4f}, .color = teal, .kg = 23};
constexpr Stand candy_display{.size = {1.82f, 1.78f, 1.48f}, .color = red, .kg = 38};
constexpr Stand self_checkout{.size = {1.75f, 1.48f, 1.32f}, .color = teal, .kg = 65};
constexpr Stand service_counter{.size = {2.45f, 1.88f, 4.1f}, .color = 0xad356a, .kg = 120};

constexpr Stand misting_rack{.size = {2.4f, 1.82f, 4.9f}, .color = 0x288457, .kg = 100};
constexpr Stand weighing_scale{.size = {1.65f, 1.7f, 1.65f}, .color = wood, .kg = 40};
constexpr Stand bread_counter{.size = {2.6f, 1.5f, 4.3f}, .color = wood, .kg = 85};
constexpr Stand butcher_counter{.size = {3.1f, 1.74f, 4.54f}, .color = red, .kg = 130};
constexpr Stand fish_counter{.size = {3.1f, 1.74f, 4.54f}, .color = teal, .kg = 130};
constexpr Stand fridge_case{.size = {2.14f, 4, 2.14f}, .color = 0x407799, .kg = 145};
constexpr Stand dairy_table{.size = {2.14f, 1.18f, 1.32f}, .color = teal, .kg = 58};
constexpr Stand upright_freezer{.size = {2.36f, 3.88f, 1.94f}, .color = ice, .kg = 142, .yaw = -quarter};
constexpr Stand chest_freezer{.size = {2.72f, 1.68f, 4.72f}, .color = 0x358cb9, .kg = 93};

constexpr Stand pallet_base{.size = {2.55f, pallet_height, 2.23f}, .color = wood, .kg = 18};
constexpr Stand stockroom_door{.size = {3.46f, 5.23f, .21f}, .color = teal, .kg = 29};
constexpr Stand pallet_jack{.size = {1.35f, .52f, 2.45f}, .color = yellow, .kg = 48};

struct Shelving {
    float width, depth, bottom, pitch;
    int levels;
    uint32_t color;
};

constexpr Shelving bread_rack{.width = 2.6f, .depth = 4.3f, .bottom = .63f, .pitch = .77f, .levels = 4, .color = wood};
constexpr Shelving warehouse_rack{
    .width = 4.68f, .depth = 2.55f, .bottom = .22f, .pitch = 2.46f, .levels = 3, .color = 0x285b92};
constexpr Shelving soda_rack{.width = 2.64f, .depth = 2.2f, .bottom = .25f, .pitch = .8f, .levels = 4, .color = 0x258db2};
}
