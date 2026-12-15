#include "store.h"

using namespace tumble;
using namespace layout;

void Store::bakery() {
    struct Bakery {
        Product &item;
        uint32_t canopy;
    };
    const Bakery bakery[] = {
        {.item = goods.bread, .canopy = cream},
        {.item = goods.bread, .canopy = red},
        {.item = goods.cakes, .canopy = cream},
        {.item = goods.baguettes, .canopy = red},
    };
    constexpr Float3 awning_size{3.45f, 1.05f, 4.27f};
    for (int i = 0; i < int(std::size(bakery)); ++i) {
        const auto &bay = bakery[i];
        float z = 12 - i * 4.4f;
        if (bay.item.mesh == LOAF) {
            shelving({-44, 0, z}, bread_rack);
            trim({.center = {0, 4.3f, 0}, .size = awning_size, .color = bay.canopy, .mesh = AWNING});
            for (int level = 0; level < bread_rack.levels; level++)
                for (int k = -4; k <= 4; k++)
                    for (int a = -1; a <= 1; a++)
                        put(bay.item, -44 + a * .68f, .71f + level * bread_rack.pitch, z + k * .44f, cream);
            stocked();
            continue;
        }
        stand({-44, .75f, z}, bread_counter);
        trim({.center = {0, 3.55f, 0}, .size = awning_size, .color = bay.canopy, .mesh = AWNING});
        trim({.center = {-1.15f, 2.35f, 0}, .size = {.21f, 3.2f, 4.2f}, .color = pine});
        if (bay.item.mesh == CAKE) {
            trim({.center = {1.25f, 1.72f, 0}, .size = {.1f, .09f, 4.22f}, .color = ice});
            for (float side : {-1.f, 1.f})
                trim({.center = {1.25f, 1.2475f, side * 2.06f}, .size = {.1f, .855f, .1f}, .color = glass});
            for (int j = -2; j <= 2; j++)
                for (int k = 0; k < 2; k++)
                    put(bay.item, -44.4f + k * .85f, 1.5f, z + j * .82f, red);
        } else {
            constexpr Float3 basket_size{1.25f, .55f, .76f};
            for (int k = -2; k <= 2; k++) {
                prop(block(basket_size), {-43.6f, 1.775f, z + k * .83f}, basket_size, pine, BASKET, 2);
                for (int j = -1; j <= 1; j++)
                    put(bay.item, -43.6f + .34f * j, 2.05f, z + k * .83f, pine);
            }
        }
        stocked();
    }
}

void Store::fresh_counters() {
    struct Counter {
        Product &product;
        Stand stand;
        uint32_t color;
        float spacing_x, spacing_z;
    };
    const Counter counters[] = {
        {.product = goods.steaks, .stand = butcher_counter, .color = red, .spacing_x = .78f, .spacing_z = .8f},
        {.product = goods.fish, .stand = fish_counter, .color = ice, .spacing_x = .76f, .spacing_z = .84f},
    };
    int index = 0;
    for (const auto &counter : counters) {
        for (int bay = 0; bay < 4; ++bay) {
            float z = -7 - index++ * 4.62f;
            bool fish = counter.product.mesh == FISH;
            stand({-43, .87f, z}, counter.stand);
            trim({.center = {0, .87f, 0}, .size = {3.16f, .1f, 4.60f}, .color = fish ? ice : cream});
            trim({.center = {0, -.58f, 0}, .size = {3.16f, .21f, 4.46f}, .color = navy});
            for (float side : {-1.f, 1.f}) {
                trim({.center = {1.51f, 1.5675f, side * 2.19f}, .size = {.09f, .825f, .1f}, .color = glass});
                trim({.center = {-.02f, 1.46f, side * 2.19f}, .size = {2.97f, .99f, .06f}, .color = glass});
            }
            if (fish) {
                for (int j = 0; j < 9; j++)
                    for (int k = 0; k < 5; k++)
                        trim({.center = {-1.25f + .62f * k, .94f, (j - 4) * .47f},
                              .size = {.59f, .19f, .46f},
                              .color = (j + k) % 2 ? ice : cream,
                              .mesh = EGG});
            }
            trim({.center = {1.5f, 2.04f, 0}, .size = {.12f, .12f, 4.48f}, .color = ice});
            trim({.center = {1.51f, 1.0375f, 0}, .size = {.09f, .235f, 4.48f}, .color = glass});
            for (int a = -1; a <= 1; a++)
                for (int k = -2; k <= 2; k++) {
                    put(counter.product, -43 + a * counter.spacing_x, 1.74f, z + k * counter.spacing_z, counter.color);
                }
            stocked();
        }
    }
}

void Store::chilled() {
    struct Dairy {
        Product &item;
        int cases, columns, rows;
        uint32_t color;
    };
    const Dairy dairy[] = {
        {.item = goods.milk, .cases = 10, .columns = 5, .rows = 3, .color = 0x378af1},
        {.item = goods.cheese, .cases = 6, .columns = 4, .rows = 2, .color = yellow},
        {.item = goods.eggs, .cases = 6, .columns = 8, .rows = 4, .color = cream},
    };
    auto fridge = [&](int i) {
        float x = -43.5f + i * 2.19f;
        stand({x, 2, -45.64f}, fridge_case);
        trim({.center = {0, 0, 1.11f}, .size = {1.95f, 3.85f, 1}, .color = COLD | ice, .mesh = PANEL});
        trim({.center = {0, 0, 1.15f}, .size = {1.77f, 3.49f, 1}, .color = COLD | glass, .mesh = PANEL});
        for (int level = 0; level < 4; level++)
            trim({.center = {0, -1.66f + level * .82f, 1.19f},
                  .size = {1.87f, .13f, 1},
                  .color = COLD | cream,
                  .mesh = PANEL});
        trim({.center = {.8f, -.11f, 1.27f}, .size = {.09f, 1.32f, .24f}, .color = navy});
        return x;
    };
    constexpr int frozen_cases = 9;
    int index = 0;
    while (index < frozen_cases)
        fridge(index++);
    for (const auto &section : dairy) {
        for (int i = 0; i < section.cases; ++i) {
            float x = fridge(index++);
            stand({x, .59f, -43.86f}, dairy_table);
            objects.back().instance.size.y = 1.06f;
            objects.back().instance.position.y = -.06f;
            trim({.center = {0, .53f, 0}, .size = {2.18f, .12f, 1.25f}, .color = COLD | ice});
            for (int a = 0; a < section.columns; ++a)
                for (int b = 0; b < section.rows; ++b)
                    put(section.item, x + ((a + .5f) / section.columns - .5f) * 2.05f, 1.18f,
                        -43.86f + ((b + .5f) / section.rows - .5f) * 1.18f, section.color);
            stocked();
        }
    }
}

void Store::freezers() {
    for (int i = 0; i < 14; i++) {
        float z = -29 + i * 2.48f;
        stand({45.6f, 1.94f, z}, upright_freezer);
        constexpr Part freezer_front[] = {
            {.center = {0, 0, 1}, .size = {2.28f, 3.72f, .14f}, .color = ice, .mesh = FRIDGE},
            {.center = {0, .37f, 1.105f}, .size = {1.99f, 2.26f, 1}, .color = COLD | glass, .mesh = PANEL},
            {.center = {.87f, .26f, 1.16f}, .size = {.08f, 1.24f, .11f}, .color = navy},
        };
        for (const Part &part : freezer_front)
            trim(part);
    }
    for (int k = 0; k < 6; k++) {
        float z = -24 + k * 5;
        stand({37, .84f, z}, chest_freezer);
        trim({.center = {0, .8f, 0}, .size = {2.79f, .19f, 4.8f}, .color = COLD | cream});
        for (float s : {-1.f, 1.f}) {
            trim({.center = {0, .93f, s * 1.16f}, .size = {2.54f, .09f, 2.17f}, .color = COLD | glass});
            trim({.center = {0, .99f, s * .22f}, .size = {.62f, .08f, .11f}, .color = navy});
        }
    }
}
