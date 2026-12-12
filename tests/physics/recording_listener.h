#pragma once

#include <stdint.h>

#include "tumble/physics/events.h"
#include "tumble/physics/world.h"

constexpr uint32_t RECORDED_CALL_CAPACITY = 1u << 18;

/**
 * a contact listener safe to call from several threads at once: each call is recorded as a word made from its arguments, in
 * whatever order the calls came, and its answers are functions of its arguments alone, so any run of a step must hear the
 * same words in some order. it rejects some body pairs and contacts and changes some contacts' settings
 */
struct RecordingListener {
    ContactListener listener;
    uint64_t *calls;
    uint32_t call_count;
    uint32_t overflowed;
    uint32_t pair_modulus;
    uint32_t contact_modulus;
    bool changes_settings;
};

namespace recording_listener {

inline uint64_t mix(uint64_t h, uint64_t v) {
    h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
    h *= 0xff51afd7ed558ccdull;
    return h ^ (h >> 32);
}

inline uint64_t bits(float f) { return f != f ? 0x7fc00000u : __builtin_bit_cast(uint32_t, f); }

inline void record(RecordingListener &recorder, uint64_t word) {
    const uint32_t slot = __atomic_fetch_add(&recorder.call_count, 1u, __ATOMIC_RELAXED);
    if (slot >= RECORDED_CALL_CAPACITY) {
        __atomic_store_n(&recorder.overflowed, 1u, __ATOMIC_RELAXED);
        return;
    }
    recorder.calls[slot] = word;
}

inline RecordingListener &of(ContactListener &listener) { return *static_cast<RecordingListener *>(listener.context); }

inline bool on_pair(ContactListener &listener, const PairEvent &pair) {
    RecordingListener &recorder = of(listener);
    uint64_t word = mix(1, pair.body_id_a);
    word = mix(word, pair.body_id_b);
    word = mix(word, (uint64_t)pair.contact_index);
    record(recorder, word);
    return recorder.pair_modulus == 0 || (pair.body_id_a * 2654435761u + pair.body_id_b * 40503u) % recorder.pair_modulus != 0;
}

inline bool on_validate(ContactListener &listener, const ContactEvent &contact) {
    RecordingListener &recorder = of(listener);
    uint64_t word = mix(2, contact.body_id_a);
    word = mix(word, contact.body_id_b);
    word = mix(word, contact.sub_shape_id_a);
    word = mix(word, contact.sub_shape_id_b);
    word = mix(word, bits(contact.penetration));
    record(recorder, word);
    return recorder.contact_modulus == 0 || ((uint32_t)contact.contact_index * 31u + (contact.sub_shape_id_a ^ contact.sub_shape_id_b) * 7u) % recorder.contact_modulus != 0;
}

inline void hear(RecordingListener &recorder, uint64_t kind, const ContactEvent &contact, ContactSettings &settings) {
    uint64_t word = mix(kind, contact.body_id_a);
    word = mix(word, contact.body_id_b);
    word = mix(word, contact.sub_shape_id_a);
    word = mix(word, contact.sub_shape_id_b);
    word = mix(word, bits(contact.penetration));
    word = mix(word, bits(settings.combined_friction));
    word = mix(word, bits(settings.combined_restitution));
    record(recorder, word);
    if (!recorder.changes_settings) return;
    settings.combined_friction *= 0.5f + 0.25f * (float)((contact.body_id_a + contact.body_id_b) % 3);
    settings.combined_restitution = ((contact.sub_shape_id_a ^ contact.sub_shape_id_b) & 1) != 0 ? 0.2f : settings.combined_restitution;
    settings.inv_mass_scale_1 = (contact.body_id_a % 5) == 0 ? 0.5f : 1.0f;
}

inline void on_added(ContactListener &listener, const ContactEvent &contact, ContactSettings &settings) { hear(of(listener), 3, contact, settings); }

inline void on_persisted(ContactListener &listener, const ContactEvent &contact, ContactSettings &settings) { hear(of(listener), 4, contact, settings); }

inline void on_removed(ContactListener &listener, const ContactRemovedEvent &removed) {
    uint64_t word = mix(5, removed.body_id_a);
    word = mix(word, removed.body_id_b);
    word = mix(word, removed.sub_shape_id_a);
    word = mix(word, removed.sub_shape_id_b);
    record(of(listener), word);
}

inline void sort_words(uint64_t *words, uint32_t count) {
    for (uint32_t gap = count / 2; gap > 0; gap /= 2) {
        for (uint32_t i = gap; i < count; i++) {
            const uint64_t value = words[i];
            uint32_t j = i;
            for (; j >= gap && words[j - gap] > value; j -= gap) words[j] = words[j - gap];
            words[j] = value;
        }
    }
}

}  // namespace recording_listener

inline void start_recording(RecordingListener &recorder, World &world, uint32_t pair_modulus, uint32_t contact_modulus, bool changes_settings) {
    recorder.calls = new uint64_t[RECORDED_CALL_CAPACITY];
    recorder.call_count = 0;
    recorder.overflowed = 0;
    recorder.pair_modulus = pair_modulus;
    recorder.contact_modulus = contact_modulus;
    recorder.changes_settings = changes_settings;
    recorder.listener = {recording_listener::on_pair,      recording_listener::on_validate, recording_listener::on_added,
                         recording_listener::on_persisted, recording_listener::on_removed,  &recorder};
    world::set_contact_listener(world, &recorder.listener);
}

inline void stop_recording(RecordingListener &recorder) {
    delete[] recorder.calls;
    recorder.calls = nullptr;
}

/** the calls heard since the last take, sorted, folded to one word with their count; the recorder starts over */
inline uint64_t take_recorded_calls(RecordingListener &recorder) {
    uint32_t count = recorder.call_count;
    if (count > RECORDED_CALL_CAPACITY) count = RECORDED_CALL_CAPACITY;
    recording_listener::sort_words(recorder.calls, count);
    uint64_t folded = recording_listener::mix(6, count);
    for (uint32_t i = 0; i < count; i++) folded = recording_listener::mix(folded, recorder.calls[i]);
    if (recorder.overflowed != 0) folded = ~0ull;
    recorder.call_count = 0;
    return folded;
}
