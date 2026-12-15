#include "editor.h"

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

void Editor::init() {
#ifdef __EMSCRIPTEN__
    char code[2 * cells + 1]{};
    EM_ASM({
        const hash = location.hash.slice(1);
        if (hash.length < $1) stringToUTF8(hash, $0, $1);
    }, code, sizeof(code));
    if (session.track.decode(code)) {
        number = 3;
        for (int i = 0; i < 3; ++i)
            if (session.track == layout(i)) number = i;
        circuit = Circuit(session.track);
    }
#endif
    active = session.track.start() < 0;
    if (!active) start_race(session);
}

void Editor::share() const {
#ifdef __EMSCRIPTEN__
    std::string code = session.track.encode();
    EM_ASM({ history.replaceState(null, "", "#" + UTF8ToString($0)); }, code.c_str());
#endif
}

void Editor::select(int index) {
    apply(layout(index));
    number = index;
    if (!active) start_race(session);
}

void Editor::toggle() {
    if (active && session.track.start() < 0) return;
    if (!active) before = session.revision;
    active = !active;
    hover = -1;
    if (!active && before != session.revision) start_race(session);
}

void Editor::apply(Track track, bool undo) {
    if (track == session.track) return;
    if (!undo) {
        if (history.size() == 128) history.erase(history.begin());
        history.push_back(session.track);
    }
    session.track = track;
    ++session.revision;
    number = 3;
    circuit = Circuit(track);
    share();
}

void Editor::rotate() {
    brush.rotation = (brush.rotation + 1) % 4;
}

void Editor::key(sapp_keycode code) {
    if (code == SAPP_KEYCODE_R) rotate();
    if (code == SAPP_KEYCODE_Z && !history.empty()) {
        Track previous = history.back();
        history.pop_back();
        apply(previous, true);
    }
    if (code == SAPP_KEYCODE_ENTER) toggle();
}

void Editor::mouse(const sapp_event &event) {
    const bool click = event.type == SAPP_EVENTTYPE_MOUSE_DOWN;
    if (event.type == SAPP_EVENTTYPE_MOUSE_SCROLL) {
        rotate();
        return;
    }
    if (!click && event.type != SAPP_EVENTTYPE_MOUSE_MOVE) return;
    int x = int(event.mouse_x * 640 / sapp_widthf());
    int y = int(event.mouse_y * 360 / sapp_heightf());
    int col = (x - board_x) / cell_pixels, row = (y - board_y) / cell_pixels;
    hover = x >= board_x && y >= board_y && col < side && row < side ? row * side + col : -1;
    if (click && event.mouse_button == SAPP_MOUSEBUTTON_MIDDLE) {
        if (hover >= 0 && session.track.grid[hover].piece != EMPTY) {
            Track track = session.track;
            Tile &t = track.grid[hover];
            t.rotation = (t.rotation + 1) % 4;
            apply(track);
        } else rotate();
        return;
    }
    bool left = click ? event.mouse_button == SAPP_MOUSEBUTTON_LEFT : event.modifiers & SAPP_MODIFIER_LMB;
    bool right = click ? event.mouse_button == SAPP_MOUSEBUTTON_RIGHT : event.modifiers & SAPP_MODIFIER_RMB;
    if (hover >= 0 && (left || right)) {
        Track track = session.track;
        track.place(hover, right || brush.piece == EMPTY ? Tile{} : brush);
        apply(track);
    }
    if (!click || !left) return;
    int slot = (y - palette_y) / palette_height;
    if (x >= palette_x && x < palette_x + 130 && y >= palette_y && slot < PIECE_COUNT)
        brush.piece = Piece((slot + 1) % PIECE_COUNT);
    if (x < tools_x || x >= tools_x + 130) return;
    if (y >= palette_y && slot < 3) select(slot);
    if (y >= rotate_y && y < rotate_y + 20) rotate();
    if (y >= rotate_y + 24 && y < rotate_y + 44) key(SAPP_KEYCODE_Z);
    if (y >= drive_y && y < drive_y + 32) toggle();
}
