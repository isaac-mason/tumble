#pragma once

#include "tumble/physics/events.h"
#include "tumble/physics/world.h"
#include "test.h"

/**
 * a world's pairs and contacts of its last step, recorded by a contact listener, which may reject or change them
 * through the hooks; step_events gives the log of the world's last step
 */
struct EventLog {
    World *world;
    ContactListener listener;
    uint32_t step_index;
    collections::Array<PairEvent> pairs;
    collections::Array<ContactEvent> contacts_added;
    collections::Array<ContactEvent> contacts_persisted;
    /** each added or persisted contact's settings as the step built them, before change_contact */
    collections::Array<ContactSettings> settings_added;
    collections::Array<ContactSettings> settings_persisted;
    collections::Array<ContactRemovedEvent> contacts_removed;
    bool (*reject_pair)(EventLog &log, const PairEvent &pair);
    bool (*reject_contact)(EventLog &log, const ContactEvent &contact);
    void (*change_contact)(EventLog &log, const ContactEvent &contact, ContactSettings &settings);
    void *user;
};

namespace event_log {

static constexpr uint32_t MAX_LOGS = 16;

inline EventLog *&slot(uint32_t i) {
    static EventLog *logs[MAX_LOGS] = {};
    return logs[i];
}

inline void sync(EventLog &log) {
    if (log.step_index == log.world->step_index) return;
    log.step_index = log.world->step_index;
    log.pairs.length = 0;
    log.contacts_added.length = 0;
    log.contacts_persisted.length = 0;
    log.settings_added.length = 0;
    log.settings_persisted.length = 0;
    log.contacts_removed.length = 0;
}

inline EventLog &of(ContactListener &listener) {
    EventLog &log = *static_cast<EventLog *>(listener.context);
    sync(log);
    return log;
}

inline bool on_pair(ContactListener &listener, const PairEvent &pair) {
    EventLog &log = of(listener);
    log.pairs.push(pair);
    return log.reject_pair == nullptr || !log.reject_pair(log, pair);
}

inline bool on_validate(ContactListener &listener, const ContactEvent &contact) {
    EventLog &log = of(listener);
    return log.reject_contact == nullptr || !log.reject_contact(log, contact);
}

inline void on_added(ContactListener &listener, const ContactEvent &contact, ContactSettings &settings) {
    EventLog &log = of(listener);
    log.contacts_added.push(contact);
    log.settings_added.push(settings);
    if (log.change_contact != nullptr) log.change_contact(log, contact, settings);
}

inline void on_persisted(ContactListener &listener, const ContactEvent &contact, ContactSettings &settings) {
    EventLog &log = of(listener);
    log.contacts_persisted.push(contact);
    log.settings_persisted.push(settings);
    if (log.change_contact != nullptr) log.change_contact(log, contact, settings);
}

inline void on_removed(ContactListener &listener, const ContactRemovedEvent &removed) { of(listener).contacts_removed.push(removed); }

}  // namespace event_log

inline void reset(EventLog &log, World &world) {
    log.world = &world;
    log.step_index = world.step_index;
    log.pairs.length = 0;
    log.contacts_added.length = 0;
    log.contacts_persisted.length = 0;
    log.settings_added.length = 0;
    log.settings_persisted.length = 0;
    log.contacts_removed.length = 0;
    log.reject_pair = nullptr;
    log.reject_contact = nullptr;
    log.change_contact = nullptr;
    log.user = nullptr;
    log.listener = {event_log::on_pair, event_log::on_validate, event_log::on_added, event_log::on_persisted, event_log::on_removed, &log};
    world::set_contact_listener(world, &log.listener);
}

/** the log of the world's last step, listening from the first call on */
inline EventLog &step_events(World &world) {
    static uint32_t next = 0;
    for (uint32_t i = 0; i < event_log::MAX_LOGS; i++) {
        EventLog *log = event_log::slot(i);
        if (log == nullptr || log->world != &world) continue;
        if (world.events.listener != &log->listener) reset(*log, world);
        event_log::sync(*log);
        return *log;
    }
    EventLog *&log = event_log::slot(next);
    next = (next + 1) % event_log::MAX_LOGS;
    if (log == nullptr) log = new EventLog();
    reset(*log, world);
    return *log;
}
