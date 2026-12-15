#include "lap.h"

#include <algorithm>

using namespace tumble;

Lap::Lap(const Track &track, Start start) : track(track), finish(track.start()), checkpoint(finish) {
    recording.initial = start;
    for (Tile t : track.grid)
        total += t.piece == GATE;
}

void Lap::restart() {
    checkpoint = finish;
    passed = 0;
    std::fill_n(visited, cells, false);
}

bool Lap::advance(const Car &car) {
    Float3 p = car.state.position;
    int i = cell_at(p);
    if (i >= 0 && track.grid[i].piece == GATE && track.asphalt(p)) {
        Float3 delta = vec::subtract(p, center(i));
        Float3 forward = track.grid[i].forward();
        if (fabsf(vec::dot(delta, forward)) < 1 && vec::dot(car.state.velocity, forward) > 0) {
            checkpoint = i;
            if (!visited[i]) ++passed;
            visited[i] = true;
        }
    }
    if (!total && i >= 0 && i != finish && !visited[i] && track.asphalt(p)) {
        visited[i] = true;
        ++passed;
    }
    Float3 offset = vec::subtract(p, center(finish));
    float distance = vec::dot(offset, track.grid[finish].forward());
    bool crossed = previous < 0 && distance >= 0 && distance - previous < 2 && i == finish;
    previous = distance;
    return crossed && track.asphalt(p) && (total ? passed == total : passed >= 3);
}

Run::Run(const WorldSettings &settings, RaceLayers layers, const Session &session, const Course &course, Start start)
    : course(course), world(world::create(settings)), toys(course.populate(*world, layers)),
      car(*world, layers, garage[session.car], start), lap(session.track, start) {}

Run::~Run() { world::destroy(world); }

void Run::snapshot(Frame &frame) const {
    frame.instances.clear();
    frame.instances.reserve(toys.size() + racers * 9);
    car.draw(frame, false);
    for (size_t i = 0; i < toys.size(); ++i) {
        Instance model = course.toys[i].model;
        vec3f::store(model.position, rigid_body::get_position(*world, toys[i]));
        quatf::store(model.rotation, rigid_body::get_quaternion(*world, toys[i]));
        frame.instances.push_back(model);
    }
    frame.heading = car.state.rotation;
    frame.sliding = car.sliding;
    frame.grounded = car.grounded;
    frame.speed = car.speed;
    frame.boost = car.state.boost;
    frame.ticks = int(lap.recording.inputs.size());
    frame.gates = lap.passed;
    frame.total = lap.total;
    frame.workers = world->settings.tasks.worker_count;
    frame.awake = world::get_num_active_bodies(*world);
    frame.bodies = int(toys.size()) + 1;
}
