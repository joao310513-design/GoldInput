#pragma once
#include "controllers.h"
#include "generic_hid.h"

struct BootKeyboard {
    uint8_t modifiers;
    uint8_t keys[32];
};

struct BootMouse {
    uint8_t buttons;
    int16_t x, y;
};

struct KbdField {
    uint16_t bit;
    uint8_t size, count;
    uint16_t usage_min, usage_max, usage;
    uint8_t variable;
};

struct KbdLayout {
    uint8_t id, ids, count;
    uint16_t bits;
    KbdField fields[64];
};

static inline uint32_t kbd_item_value(const uint8_t *p, unsigned n) {
    uint32_t v = 0;
    for (unsigned i = 0; i < n && i < 4; ++i)
        v |= (uint32_t)p[i] << (8 * i);
    return v;
}

static inline bool parse_keyboard_hid(
    const uint8_t *p, size_t n, KbdLayout &out
) {
    if (!p || !n) return false;

    KbdLayout result = {};
    uint32_t page = 0, report_size = 0, report_count = 0;
    uint32_t report_id = 0, usage = 0, usage_min = 0, usage_max = 0;
    uint32_t bitpos[256] = {};
    bool in_keyboard = false;

    uint32_t stack_page[8], stack_size[8], stack_count[8], stack_id[8];
    unsigned sp = 0;

    for (size_t i = 0; i < n;) {
        uint8_t b = p[i++];

        if (b == 0xfe) {
            if (i + 2 > n) break;
            unsigned len = p[i];
            i += 2 + len;
            continue;
        }

        unsigned sz = b & 3;
        if (sz == 3) sz = 4;

        unsigned type = (b >> 2) & 3;
        unsigned tag = (b >> 4) & 15;

        if (i + sz > n) break;

        uint32_t v = kbd_item_value(p + i, sz);

        if (type == 1) {
            if (tag == 0) page = v;
            else if (tag == 7) report_size = v;
            else if (tag == 8) report_id = v;
            else if (tag == 9) report_count = v;
            else if (tag == 10 && sp < 8) {
                stack_page[sp] = page;
                stack_size[sp] = report_size;
                stack_count[sp] = report_count;
                stack_id[sp] = report_id;
                ++sp;
            } else if (tag == 11 && sp) {
                --sp;
                page = stack_page[sp];
                report_size = stack_size[sp];
                report_count = stack_count[sp];
                report_id = stack_id[sp];
            }
        } else if (type == 2) {
            if (tag == 0) usage = v;
            else if (tag == 1) usage_min = v;
            else if (tag == 2) usage_max = v;
        } else if (type == 0) {
            if (tag == 10) {
                if (page == 1 && usage == 6)
                    in_keyboard = true;

                usage = usage_min = usage_max = 0;
            } else if (tag == 12) {
                in_keyboard = false;
            } else if (tag == 8 && in_keyboard && page == 7
                       && report_size && report_count
                       && report_id < 256) {
                uint32_t total = report_size * report_count;
                if (total > 4096) return false;

                if (result.count < 64) {
                    KbdField &f = result.fields[result.count++];
                    f.bit = (uint16_t)bitpos[report_id];
                    f.size = (uint8_t)report_size;
                    f.count = (uint8_t)(report_count > 255 ? 255 : report_count);
                    f.usage = (uint16_t)usage;
                    f.usage_min = (uint16_t)usage_min;
                    f.usage_max = (uint16_t)usage_max;
                    f.variable = (v & 2) ? 1 : 0;
                }

                bitpos[report_id] += total;

                if (report_id) {
                    result.ids = 1;
                    result.id = (uint8_t)report_id;
                }

                usage = usage_min = usage_max = 0;
            } else if (tag == 8) {
                if (report_id < 256)
                    bitpos[report_id] += report_size * report_count;

                usage = usage_min = usage_max = 0;
            } else if (tag == 9 || tag == 11) {
                usage = usage_min = usage_max = 0;
            }
        }

        i += sz;
    }

    if (!result.count) return false;

    result.bits = (uint16_t)(
        bitpos[result.id] > 65535 ? 65535 : bitpos[result.id]
    );

    out = result;
    return true;
}

static inline bool decode_keyboard_report(
    const KbdLayout &h, const uint8_t *p, size_t n, BootKeyboard &out
) {
    if (!p || !h.count) return false;

    if (h.ids) {
        if (!n || p[0] != h.id) return false;
        ++p;
        --n;
    }

    if (n * 8 < h.bits) return false;

    BootKeyboard k = {};

    for (unsigned i = 0; i < h.count; ++i) {
        const KbdField &f = h.fields[i];

        for (unsigned j = 0; j < f.count; ++j) {
            unsigned bit = f.bit + j * f.size;
            uint32_t raw = 0;

            for (unsigned b = 0; b < f.size && b < 32; ++b) {
                raw |= (
                    (p[(bit + b) / 8] >> ((bit + b) % 8)) & 1u
                ) << b;
            }

            if (!raw) continue;

            if (f.variable) {
                unsigned u = f.usage
                    ? f.usage + j
                    : (unsigned)f.usage_min + j;

                if (u >= 0xe0 && u <= 0xe7) {
                    k.modifiers |= (uint8_t)(1u << (u - 0xe0));
                } else if (u >= 1 && u <= 255) {
                    unsigned slot = 0;
                    while (slot < 32 && k.keys[slot])
                        ++slot;

                    if (slot < 32)
                        k.keys[slot] = (uint8_t)u;
                }
            } else if (raw <= 255) {
                if (raw >= 0xe0 && raw <= 0xe7) {
                    k.modifiers |= (uint8_t)(1u << (raw - 0xe0));
                } else {
                    unsigned slot = 0;
                    while (slot < 32 && k.keys[slot])
                        ++slot;

                    if (slot < 32)
                        k.keys[slot] = (uint8_t)raw;
                }
            }
        }
    }

    out = k;
    return true;
}

static inline bool decode_keyboard(
    const uint8_t *p, size_t n, BootKeyboard &out
) {
    if (!p || n < 8) return false;

    BootKeyboard k = {};
    k.modifiers = p[0];

    for (unsigned i = 0; i < 6; ++i) {
        if (p[i + 2] >= 1 && p[i + 2] <= 3) {
            out = {};
            return false;
        }

        k.keys[i] = p[i + 2];
    }

    out = k;
    return true;
}

static inline bool decode_mouse(
    const uint8_t *p, size_t n, BootMouse &out
) {
    if (!p || n < 3) return false;

    out = {
        uint8_t(p[0] & 7),
        (int8_t)p[1],
        (int8_t)p[2]
    };

    return true;
}

static inline bool decode_mouse_report(
    const HidLayout &h, const uint8_t *p, size_t n, BootMouse &out
) {
    if (!p || !h.count) return false;

    if (h.ids) {
        if (!n || *p != h.id) return false;
        ++p;
        --n;
    }

    if (n * 8 < h.bits) return false;

    BootMouse m = {};

    for (unsigned i = 0; i < h.count; ++i) {
        const HidField &f = h.fields[i];
        uint32_t raw = 0;

        for (unsigned b = 0; b < f.size; ++b) {
            raw |= (
                (p[(f.bit + b) / 8] >> ((f.bit + b) % 8)) & 1u
            ) << b;
        }

        int32_t value = (int32_t)raw;

        if (f.lo < 0 && f.size && (raw & (1u << (f.size - 1)))) {
            value = (int32_t)(raw | (~0u << f.size));
        }

        if (f.page == 9 && f.usage >= 1 && f.usage <= 8 && value)
            m.buttons |= 1u << (f.usage - 1);

        if (f.page == 1 && f.usage == 0x30)
            m.x = (int16_t)value;

        if (f.page == 1 && f.usage == 0x31)
            m.y = (int16_t)value;
    }

    out = m;
    return true;
}

static inline bool decode_mouse_compatible(
    const HidLayout &layout, bool described,
    const uint8_t *p, size_t n, BootMouse &out
) {
    if (described)
        return decode_mouse_report(layout, p, n, out);

    return decode_mouse(p, n, out);
}

static inline bool key_down(const BootKeyboard &k, uint8_t code) {
    for (unsigned i = 0; i < 32; ++i)
        if (k.keys[i] == code)
            return true;

    return false;
}

static inline Mapped map_keyboard(const BootKeyboard &k) {
    Mapped m = neutral_pad();

    int x = (int)key_down(k, 7) - (int)key_down(k, 4);
    int y = (int)key_down(k, 22) - (int)key_down(k, 26);

    m.lx = x < 0 ? 0 : x > 0 ? 255 : 128;
    m.ly = y < 0 ? 0 : y > 0 ? 255 : 128;

    const uint8_t keys[] = {
        44, 8, 20, 40, 41, 82, 81, 80, 79, 21, 9
    };

    const uint32_t buttons[] = {
        0x4000, 0x8000, 0x1000, 8, 0x100000,
        0x10, 0x40, 0x80, 0x20, 0x400, 0x800
    };

    for (unsigned i = 0; i < sizeof(keys); ++i) {
        if (key_down(k, keys[i]))
            m.buttons |= buttons[i];
    }

    if (k.modifiers & 0x11) m.buttons |= 0x2000;
    if (k.modifiers & 0x22) m.buttons |= 2;

    return m;
}

struct MouseWindow {
    int x, y;
    uint8_t buttons;
    uint64_t since;
    Mapped last;
};

static inline int bounded_delta(int x) {
    return x < -512 ? -512 : x > 512 ? 512 : x;
}

static inline void add_mouse(MouseWindow &w, const BootMouse &m) {
    w.x = bounded_delta(w.x + m.x);
    w.y = bounded_delta(w.y + m.y);
    w.buttons = m.buttons;
}

static inline uint8_t mouse_axis(int delta) {
    if (!delta) return 128;

    int magnitude = delta < 0 ? -delta : delta;
    int offset = 32 + magnitude * 4;
    int v = 128 + (delta < 0 ? -offset : offset);

    return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
}

static inline Mapped sample_mouse(MouseWindow &w, uint64_t now) {
    if (!w.since || now < w.since) {
        w.since = now;
        w.last = neutral_pad();
    }

    if (now - w.since >= 16000) {
        w.last.rx = mouse_axis(w.x);
        w.last.ry = mouse_axis(w.y);
        w.x = w.y = 0;
        w.since = now;
    }

    w.last.buttons = 0;
    w.last.l2 = (w.buttons & 2) ? 255 : 0;
    w.last.r2 = (w.buttons & 1) ? 255 : 0;

    if (w.buttons & 4)
        w.last.buttons |= 4;

    triggers(w.last);
    return w.last;
}
