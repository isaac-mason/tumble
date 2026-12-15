#include "rivals.h"

#include <algorithm>

struct Skill {
    float lane, pace, corner;
    float look = .40f, braking = 19, anticipate = .11f;
    int patience = 3 * frequency;
};

constexpr Skill skills[] = {
    {0, .92f, 18}, {-3.4f, .91f, 17}, {3.4f, .95f, 18}, {-1.6f, .98f, 19}, {1.6f, .93f, 17.5f}
};

Rival::Rival(Run &player, RaceLayers layers, int model, Start start)
    : car(*player.world, layers, garage[model], start), lap(player.lap.track, start) {}

Race::Race(Run &player, RaceLayers layers, int model)
    : player(player), lines{{player.lap.track, false}, {player.lap.track, true}}, model(model) {
    if (!lines[0].length) return;
    if (!lines[1].length) lines[1] = lines[0];
    for (auto &line : lines) line.align(lines[0]);
    rivals.reserve(racers - 1);
    constexpr float grid[racers] = {10, -4, -3, 3, 4};
    for (int i = 0; i < racers; ++i) {
        Start start = spawn(player.lap.track, player.lap.finish);
        start.position = vec::add(start.position, vec::rotate(start.rotation, {skills[i].lane, 0, grid[i]}));
        drivers[i].progress = -grid[i] / tile;
        drivers[i].route = i % 2;
        if (i) rivals.emplace_back(player, layers, (model + i) % racers, start);
        else player.car.reset(start);
    }
}

unsigned Race::steer(int i, Car &car, const Lap &lap) {
    auto &driver = drivers[i];
    const auto &skill = skills[i];
    const auto &line = lines[driver.route];
    const auto &s = car.state;
    if (driver.stalled > skill.patience || cell_at(s.position) < 0 || vec::rotate(s.rotation, {0, 1, 0}).y < 0) {
        Start start = spawn(lap.track, lap.checkpoint);
        start.position = vec::add(start.position, vec::rotate(start.rotation, {skill.lane, 0, 0}));
        car.reset(start);
        driver.progress = driver.furthest = float(line.index[lap.checkpoint]);
        driver.stalled = 0;
    }

    float look = 6 + skill.look * car.speed;
    Float3 aim = line.target(driver.progress + look / tile, skill.lane);
    Float3 forward = vec::rotate(s.rotation, {0, 0, -1});
    Float3 right = {-forward.z, 0, forward.x};
    float limit = skill.pace * car.tune.top_speed;
    float bend = line.bend(driver.progress);
    limit = std::min(limit, sqrtf(skill.corner * skill.corner + 2 * skill.braking * bend));
    if (i) {
        Float3 gap = vec::subtract(player.car.state.position, s.position);
        float ahead = vec::dot(gap, forward), side = vec::dot(gap, right);
        if (ahead > 0 && ahead < 10 && fabsf(side) < 2.8f) {
            aim = vec::scale_and_add(aim, right, side < 0 ? 3.f : -3.f);
            if (ahead < 6) limit = std::min(limit, player.car.speed + 3);
        }
    }
    Float3 delta = vec::subtract(aim, s.position);
    float angle = atan2f(vec::dot(delta, right), vec::dot(delta, forward)) + skill.anticipate * s.yaw;
    if (fabsf(angle) > .8f) limit = 10;
    unsigned turn = angle < -.035f ? LEFT : angle > .035f ? RIGHT : 0;
    return turn | (car.speed > limit + 1 ? REVERSE : car.speed < limit ? GAS : 0);
}

void Race::update(int i, Car &car, Lap &lap) {
    auto &driver = drivers[i];
    car.read();
    if (lap.advance(car)) {
        if (!driver.time && driver.lap == race_laps) {
            driver.time = ticks;
            ++finished;
        }
        if (!driver.time) ++driver.lap;
        lap.restart();
        driver.furthest = 0;
    }
    int cell = cell_at(car.state.position);
    if (!i && cell >= 0 && lines[driver.route].index[cell] < 0 && lines[1 - driver.route].index[cell] >= 0)
        driver.route = 1 - driver.route;
    const auto &line = lines[driver.route];
    driver.progress = line.locate(car.state.position, driver.progress);
    if (driver.progress > driver.furthest + .1f) {
        driver.furthest = driver.progress;
        driver.stalled = 0;
    } else ++driver.stalled;
}

float Race::distance(int i) const {
    const auto &driver = drivers[i];
    const auto &line = lines[driver.route];
    const auto &lap = i ? rivals[i - 1].lap : player.lap;
    float at = driver.progress;
    if (at >= 0) {
        int j = std::min(int(at), line.length - 1);
        at = line.distance[j] + (at - j) * (line.distance[j + 1] - line.distance[j]);
    }
    int gates = lap.total ? lap.passed : 0;
    int section = (driver.lap - 1) * (lap.total + 1) + gates;
    return section * (lines[0].length + 2) + at;
}

void Race::snapshot(Frame &frame) const {
    frame.lap = drivers[0].lap;
    frame.ticks = ticks;
    frame.bodies += int(rivals.size());
    float progress[racers];
    for (int i = 0; i < racers; ++i) {
        auto &driver = drivers[i];
        progress[i] = distance(i);
        int instance = i ? int(frame.instances.size()) : 0;
        if (i) rivals[i - 1].car.draw(frame, false);
        frame.standings[i] = {(model + i) % racers, instance, driver.lap, 1, driver.time};
    }
    for (int i = 0; i < racers; ++i)
        for (int j = 0; j < i; ++j) {
            int a = drivers[i].time, b = drivers[j].time;
            bool ahead = a || b ? a && (!b || a < b) : progress[i] > progress[j];
            ++frame.standings[ahead ? j : i].place;
        }
}
