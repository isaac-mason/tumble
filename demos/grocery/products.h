#pragma once

#include "simulation.h"
#include "tumble/tumble.h"

struct Product {
    enum Collider { BOX, SPHERE, CAPSULE, CYLINDER };
    Mesh mesh;
    tumble::Float3 size;
    float kg;
    Collider collider = BOX;
    tumble::Ref<tumble::Shape> shape{};
};

struct Products {
    Product flakes{.mesh = CEREAL, .size = {.33f, .57f, .39f}, .kg = .5f};
    Product cans{.mesh = CAN, .size = {.35f, .46f, .35f}, .kg = .44f, .collider = Product::CYLINDER};
    Product pasta{.mesh = CEREAL, .size = {.32f, .58f, .32f}, .kg = .65f};
    Product ketchup{.mesh = SAUCE, .size = {.27f, .59f, .27f}, .kg = .6f, .collider = Product::CAPSULE};
    Product chips{.mesh = BAG, .size = {.39f, .59f, .44f}, .kg = .12f};
    Product soda{.mesh = BOTTLE, .size = {.30f, .60f, .30f}, .kg = 1.4f, .collider = Product::CAPSULE};
    Product cleaner{.mesh = SAUCE, .size = {.39f, .57f, .39f}, .kg = 2, .collider = Product::CAPSULE};
    Product kibble{.mesh = SACK, .size = {.48f, .48f, .66f}, .kg = 8};
    Product balls{.mesh = TOY, .size = {.49f, .49f, .49f}, .kg = .24f, .collider = Product::SPHERE};
    Product juice{.mesh = CARTON, .size = {.36f, .57f, .36f}, .kg = 1.2f};
    Product water{.mesh = WRAP, .size = {.83f, .53f, .62f}, .kg = 12};
    Product melons{.mesh = ROUND_FRUIT, .size = {.69f, .69f, .69f}, .kg = 4, .collider = Product::SPHERE};
    Product apples{.mesh = APPLE, .size = {.43f, .43f, .43f}, .kg = .22f, .collider = Product::SPHERE};
    Product oranges{.mesh = ORANGE, .size = {.43f, .43f, .43f}, .kg = .26f, .collider = Product::SPHERE};
    Product bananas{.mesh = BANANA, .size = {.29f, .32f, .55f}, .kg = .32f};
    Product avocados{.mesh = AVOCADO, .size = {.35f, .48f, .35f}, .kg = .3f, .collider = Product::CAPSULE};
    Product carrots{.mesh = CARROT, .size = {.22f, .67f, .22f}, .kg = .15f, .collider = Product::CAPSULE};
    Product pumpkins{.mesh = PUMPKIN, .size = {.62f, .58f, .62f}, .kg = 3, .collider = Product::SPHERE};
    Product lettuce{.mesh = LETTUCE, .size = {.53f, .53f, .53f}, .kg = .54f, .collider = Product::SPHERE};
    Product bread{.mesh = LOAF, .size = {.51f, .43f, .37f}, .kg = .58f};
    Product baguettes{.mesh = BAGUETTE, .size = {.26f, 1.13f, .27f}, .kg = .4f, .collider = Product::CAPSULE};
    Product cakes{.mesh = CAKE, .size = {.73f, .53f, .73f}, .kg = 1.1f};
    Product steaks{.mesh = STEAK, .size = {.51f, .16f, .61f}, .kg = .8f};
    Product fish{.mesh = FISH, .size = {.36f, .36f, .79f}, .kg = 1.3f};
    Product milk{.mesh = CARTON, .size = {.35f, .64f, .35f}, .kg = 1};
    Product cheese{.mesh = CEREAL, .size = {.44f, .26f, .49f}, .kg = .53f};
    Product eggs{.mesh = EGG, .size = {.205f, .28f, .205f}, .kg = .075f, .collider = Product::CAPSULE};
    Product candy{.mesh = CANDY, .size = {.31f, .14f, .19f}, .kg = .09f};
    Product boxes{.mesh = PARCEL, .size = {1.18f, .87f, .94f}, .kg = 9};
};
