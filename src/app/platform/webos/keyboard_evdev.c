/*
 * Exclusive keyboard grab for webOS. Based on the approach used by the aurora-tv fork
 * (src/app/platform/webos/keyboard_evdev.c), but keys are posted back to SDL instead of
 * being sent to the host directly, so everything downstream of SDL keeps working.
 *
 * The reader thread owns the grabbed devices. It rescans /dev/input every couple of seconds
 * while capture is on, so keyboards connected mid-stream, or Bluetooth keyboards that went to
 * sleep and reconnected under a new event node, are taken too. When capture is switched off
 * (overlay open, window lost focus, stream closing) it releases every device and posts key
 * ups for whatever was still held.
 */
#include "keyboard_evdev.h"

#include "logging.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <linux/input.h>
#include <sys/ioctl.h>
#include <sys/select.h>

#include <SDL.h>

#include <sys/stat.h>

#define KBD_EVDEV_MAX_FDS 8
#define KBD_EVDEV_MAX_REJECTED 64
#define KBD_EVDEV_BUSY_MS 250u
/* How often /dev/input is looked at again for keyboards that were connected (or woke up
 * and reconnected, as Bluetooth keyboards do) after the grab started. */
#define KBD_EVDEV_RESCAN_MS 2000u
/* A keyboard found with a key held down is taken once its keys are up; look again soon. */
#define KBD_EVDEV_RETRY_MS 100u
/* ...but not forever: a device that keeps reporting a key down is taken after this long. */
#define KBD_EVDEV_DEFER_MAX_MS 3000u
/* Stored in SDL_Keysym.unused, which SDL itself always leaves at 0. */
#define KBD_EVDEV_MARKER 0x45564b42u /* "EVKB" */
#define KBD_EVDEV_KEY_BYTES ((KEY_MAX / 8) + 1)

/* A device node, by identity rather than by path: event node numbers are reused when a
 * device goes away and another one (or the same one, reconnected) comes back. */
typedef struct kbd_node_t {
    dev_t rdev;
    ino_t ino;
} kbd_node_t;

typedef struct kbd_dev_t {
    int fd;
    kbd_node_t node;
    char path[64];
    char name[64];
    /* Keys this device has pressed and not released yet, by Linux key code. */
    unsigned char held[KBD_EVDEV_KEY_BYTES];
} kbd_dev_t;

struct keyboard_evdev_t {
    /* Owned by the reader thread. */
    kbd_dev_t devs[KBD_EVDEV_MAX_FDS];
    int ndevs;
    /* Nodes that are definitely not keyboards. */
    kbd_node_t rejected[KBD_EVDEV_MAX_REJECTED];
    int nrejected;
    /* Keyboards that could not be opened or grabbed yet (retried every scan, warned about once). */
    kbd_node_t failed[KBD_EVDEV_MAX_REJECTED];
    int nfailed;
    bool active_applied;
    bool retry_soon;
    /* When grabbing was first put off because of a held key (0: not waiting). */
    Uint32 defer_since;
    Uint32 last_scan_ticks;

    /* Shared with the main thread. */
    SDL_Thread *thread;
    /* Held by the caller (until keyboard_evdev_stop) and by the reader thread. */
    SDL_atomic_t refs;
    SDL_atomic_t running;
    SDL_atomic_t active;
    int wake[2];
    volatile Uint32 last_event_ticks;
};

static inline bool has_bit(const unsigned char *bits, unsigned bit) {
    return (bits[bit / 8] & (1u << (bit % 8))) != 0;
}

static bool name_denied(const char *name) {
    if (name == NULL || name[0] == '\0') {
        return true;
    }
    /* Magic Remote and LG built-in / virtual key devices must stay with the compositor. */
    return strstr(name, "LGE") != NULL || strstr(name, "M-RCU") != NULL ||
           strstr(name, "Builtin") != NULL || strstr(name, "gpio") != NULL;
}

static bool is_keyboard(int fd, char *name, size_t name_len) {
    memset(name, 0, name_len);
    if (ioctl(fd, EVIOCGNAME(name_len - 1), name) < 0) {
        name[0] = '\0';
    }
    if (name_denied(name)) {
        return false;
    }

    /* Only grab keyboards that are physically attached. webOS also exposes virtual key
     * devices ("CHECK INPUT", "Bluetooth-audio-source", "IoT keypad", ...) that advertise
     * every key code, have no physical path, and carry system remote buttons such as
     * Settings. Grabbing those takes the buttons away from the compositor. */
    struct input_id id;
    if (ioctl(fd, EVIOCGID, &id) < 0 || (id.bustype != BUS_USB && id.bustype != BUS_BLUETOOTH)) {
        return false;
    }
    char phys[64];
    memset(phys, 0, sizeof(phys));
    if (ioctl(fd, EVIOCGPHYS(sizeof(phys) - 1), phys) < 0 || phys[0] == '\0') {
        return false;
    }

    unsigned char keycaps[(KEY_MAX / 8) + 1];
    memset(keycaps, 0, sizeof(keycaps));
    if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keycaps)), keycaps) < 0) {
        return false;
    }
    /* A real keyboard advertises letters and left ctrl. */
    if (!has_bit(keycaps, KEY_A) || !has_bit(keycaps, KEY_LEFTCTRL)) {
        return false;
    }
    /* Skip mice that also report a few keys; those belong to the evmouse path. */
    unsigned char relcaps[(REL_MAX / 8) + 1];
    memset(relcaps, 0, sizeof(relcaps));
    if (ioctl(fd, EVIOCGBIT(EV_REL, sizeof(relcaps)), relcaps) == 0 &&
        has_bit(relcaps, REL_X) && has_bit(relcaps, REL_Y) && has_bit(keycaps, BTN_LEFT) &&
        !has_bit(keycaps, KEY_Q)) {
        return false;
    }
    return true;
}

static SDL_Scancode linux_key_to_scancode(unsigned code) {
    if (code >= KEY_1 && code <= KEY_0) {
        /* KEY_1..KEY_0 and SDL_SCANCODE_1..SDL_SCANCODE_0 are both contiguous, in the same order. */
        return (SDL_Scancode) (SDL_SCANCODE_1 + (code - KEY_1));
    }
    if (code >= KEY_F1 && code <= KEY_F10) {
        return (SDL_Scancode) (SDL_SCANCODE_F1 + (code - KEY_F1));
    }
    if (code >= KEY_F13 && code <= KEY_F24) {
        return (SDL_Scancode) (SDL_SCANCODE_F13 + (code - KEY_F13));
    }
    switch (code) {
        case KEY_A: return SDL_SCANCODE_A;
        case KEY_B: return SDL_SCANCODE_B;
        case KEY_C: return SDL_SCANCODE_C;
        case KEY_D: return SDL_SCANCODE_D;
        case KEY_E: return SDL_SCANCODE_E;
        case KEY_F: return SDL_SCANCODE_F;
        case KEY_G: return SDL_SCANCODE_G;
        case KEY_H: return SDL_SCANCODE_H;
        case KEY_I: return SDL_SCANCODE_I;
        case KEY_J: return SDL_SCANCODE_J;
        case KEY_K: return SDL_SCANCODE_K;
        case KEY_L: return SDL_SCANCODE_L;
        case KEY_M: return SDL_SCANCODE_M;
        case KEY_N: return SDL_SCANCODE_N;
        case KEY_O: return SDL_SCANCODE_O;
        case KEY_P: return SDL_SCANCODE_P;
        case KEY_Q: return SDL_SCANCODE_Q;
        case KEY_R: return SDL_SCANCODE_R;
        case KEY_S: return SDL_SCANCODE_S;
        case KEY_T: return SDL_SCANCODE_T;
        case KEY_U: return SDL_SCANCODE_U;
        case KEY_V: return SDL_SCANCODE_V;
        case KEY_W: return SDL_SCANCODE_W;
        case KEY_X: return SDL_SCANCODE_X;
        case KEY_Y: return SDL_SCANCODE_Y;
        case KEY_Z: return SDL_SCANCODE_Z;

        case KEY_ESC: return SDL_SCANCODE_ESCAPE;
        case KEY_MINUS: return SDL_SCANCODE_MINUS;
        case KEY_EQUAL: return SDL_SCANCODE_EQUALS;
        case KEY_BACKSPACE: return SDL_SCANCODE_BACKSPACE;
        case KEY_TAB: return SDL_SCANCODE_TAB;
        case KEY_LEFTBRACE: return SDL_SCANCODE_LEFTBRACKET;
        case KEY_RIGHTBRACE: return SDL_SCANCODE_RIGHTBRACKET;
        case KEY_ENTER: return SDL_SCANCODE_RETURN;
        case KEY_SEMICOLON: return SDL_SCANCODE_SEMICOLON;
        case KEY_APOSTROPHE: return SDL_SCANCODE_APOSTROPHE;
        case KEY_GRAVE: return SDL_SCANCODE_GRAVE;
        case KEY_BACKSLASH: return SDL_SCANCODE_BACKSLASH;
        case KEY_COMMA: return SDL_SCANCODE_COMMA;
        case KEY_DOT: return SDL_SCANCODE_PERIOD;
        case KEY_SLASH: return SDL_SCANCODE_SLASH;
        case KEY_SPACE: return SDL_SCANCODE_SPACE;
        case KEY_CAPSLOCK: return SDL_SCANCODE_CAPSLOCK;
        case KEY_102ND: return SDL_SCANCODE_NONUSBACKSLASH;

        case KEY_F11: return SDL_SCANCODE_F11;
        case KEY_F12: return SDL_SCANCODE_F12;

        case KEY_LEFTCTRL: return SDL_SCANCODE_LCTRL;
        case KEY_RIGHTCTRL: return SDL_SCANCODE_RCTRL;
        case KEY_LEFTSHIFT: return SDL_SCANCODE_LSHIFT;
        case KEY_RIGHTSHIFT: return SDL_SCANCODE_RSHIFT;
        case KEY_LEFTALT: return SDL_SCANCODE_LALT;
        case KEY_RIGHTALT: return SDL_SCANCODE_RALT;
        case KEY_LEFTMETA: return SDL_SCANCODE_LGUI;
        case KEY_RIGHTMETA: return SDL_SCANCODE_RGUI;
        case KEY_COMPOSE: return SDL_SCANCODE_APPLICATION;
        case KEY_MENU: return SDL_SCANCODE_MENU;

        case KEY_SYSRQ: return SDL_SCANCODE_PRINTSCREEN;
        case KEY_SCROLLLOCK: return SDL_SCANCODE_SCROLLLOCK;
        case KEY_PAUSE: return SDL_SCANCODE_PAUSE;
        case KEY_INSERT: return SDL_SCANCODE_INSERT;
        case KEY_HOME: return SDL_SCANCODE_HOME;
        case KEY_PAGEUP: return SDL_SCANCODE_PAGEUP;
        case KEY_DELETE: return SDL_SCANCODE_DELETE;
        case KEY_END: return SDL_SCANCODE_END;
        case KEY_PAGEDOWN: return SDL_SCANCODE_PAGEDOWN;
        case KEY_RIGHT: return SDL_SCANCODE_RIGHT;
        case KEY_LEFT: return SDL_SCANCODE_LEFT;
        case KEY_DOWN: return SDL_SCANCODE_DOWN;
        case KEY_UP: return SDL_SCANCODE_UP;

        case KEY_NUMLOCK: return SDL_SCANCODE_NUMLOCKCLEAR;
        case KEY_KPSLASH: return SDL_SCANCODE_KP_DIVIDE;
        case KEY_KPASTERISK: return SDL_SCANCODE_KP_MULTIPLY;
        case KEY_KPMINUS: return SDL_SCANCODE_KP_MINUS;
        case KEY_KPPLUS: return SDL_SCANCODE_KP_PLUS;
        case KEY_KPENTER: return SDL_SCANCODE_KP_ENTER;
        case KEY_KPDOT: return SDL_SCANCODE_KP_PERIOD;
        case KEY_KPCOMMA: return SDL_SCANCODE_KP_COMMA;
        case KEY_KP0: return SDL_SCANCODE_KP_0;
        case KEY_KP1: return SDL_SCANCODE_KP_1;
        case KEY_KP2: return SDL_SCANCODE_KP_2;
        case KEY_KP3: return SDL_SCANCODE_KP_3;
        case KEY_KP4: return SDL_SCANCODE_KP_4;
        case KEY_KP5: return SDL_SCANCODE_KP_5;
        case KEY_KP6: return SDL_SCANCODE_KP_6;
        case KEY_KP7: return SDL_SCANCODE_KP_7;
        case KEY_KP8: return SDL_SCANCODE_KP_8;
        case KEY_KP9: return SDL_SCANCODE_KP_9;

        case KEY_BACK: return SDL_SCANCODE_AC_BACK;
        case KEY_FORWARD: return SDL_SCANCODE_AC_FORWARD;
        case KEY_REFRESH: return SDL_SCANCODE_AC_REFRESH;
        case KEY_STOP: return SDL_SCANCODE_AC_STOP;
        case KEY_SEARCH: return SDL_SCANCODE_AC_SEARCH;
        case KEY_HOMEPAGE: return SDL_SCANCODE_AC_HOME;
        case KEY_BOOKMARKS: return SDL_SCANCODE_AC_BOOKMARKS;
        case KEY_MUTE: return SDL_SCANCODE_MUTE;
        case KEY_VOLUMEDOWN: return SDL_SCANCODE_VOLUMEDOWN;
        case KEY_VOLUMEUP: return SDL_SCANCODE_VOLUMEUP;
        case KEY_PLAYPAUSE: return SDL_SCANCODE_AUDIOPLAY;
        case KEY_STOPCD: return SDL_SCANCODE_AUDIOSTOP;
        case KEY_PREVIOUSSONG: return SDL_SCANCODE_AUDIOPREV;
        case KEY_NEXTSONG: return SDL_SCANCODE_AUDIONEXT;
        default: return SDL_SCANCODE_UNKNOWN;
    }
}

static SDL_Keymod held_mods(const keyboard_evdev_t *kbd) {
    static const struct {
        unsigned code;
        SDL_Keymod mod;
    } mods[] = {
            {KEY_LEFTCTRL,   KMOD_LCTRL},
            {KEY_RIGHTCTRL,  KMOD_RCTRL},
            {KEY_LEFTSHIFT,  KMOD_LSHIFT},
            {KEY_RIGHTSHIFT, KMOD_RSHIFT},
            {KEY_LEFTALT,    KMOD_LALT},
            {KEY_RIGHTALT,   KMOD_RALT},
            {KEY_LEFTMETA,   KMOD_LGUI},
            {KEY_RIGHTMETA,  KMOD_RGUI},
    };
    unsigned result = KMOD_NONE;
    for (int i = 0; i < kbd->ndevs; i++) {
        for (size_t j = 0; j < SDL_arraysize(mods); j++) {
            if (has_bit(kbd->devs[i].held, mods[j].code)) {
                result |= mods[j].mod;
            }
        }
    }
    return (SDL_Keymod) result;
}

static void post_key(keyboard_evdev_t *kbd, SDL_Scancode scancode, bool down) {
    if (!SDL_AtomicGet(&kbd->running)) {
        /* Stopping: the session is going away, and the main thread may be holding the SDL
         * event queue lock (keyboard_evdev_stop runs from the event filter). */
        return;
    }
    kbd->last_event_ticks = SDL_GetTicks();

    SDL_Event event;
    SDL_zero(event);
    event.type = down ? SDL_KEYDOWN : SDL_KEYUP;
    event.key.state = down ? SDL_PRESSED : SDL_RELEASED;
    event.key.repeat = 0;
    event.key.keysym.scancode = scancode;
    event.key.keysym.sym = SDL_GetKeyFromScancode(scancode);
    /* Like SDL, the modifier state of a modifier key event already includes that key. */
    event.key.keysym.mod = held_mods(kbd);
    event.key.keysym.unused = KBD_EVDEV_MARKER;
    if (SDL_PushEvent(&event) < 0) {
        commons_log_warn("Input", "Keyboard evdev: failed to post key event: %s", SDL_GetError());
    }
}

static void handle_key_event(keyboard_evdev_t *kbd, kbd_dev_t *dev, const struct input_event *ev) {
    if (ev->type != EV_KEY || ev->value == 2 || ev->code > KEY_MAX) {
        /* value 2 is kernel autorepeat; the stream ignores repeats and the UI makes its own. */
        return;
    }
    SDL_Scancode scancode = linux_key_to_scancode(ev->code);
    if (scancode == SDL_SCANCODE_UNKNOWN) {
        return;
    }
    bool down = ev->value != 0;
    unsigned char mask = (unsigned char) (1u << (ev->code % 8));
    if (down) {
        dev->held[ev->code / 8] |= mask;
    } else {
        /* A key that was already down when the device was grabbed still gets its release
         * posted: the press went to the host through SDL, the release can only come from here. */
        dev->held[ev->code / 8] &= (unsigned char) ~mask;
    }
    post_key(kbd, scancode, down);
}

/* Let go of one device: release every key it still holds, so the host does not keep them
 * pressed (a key held while the grab ends, or while the keyboard disappears, never gets its
 * key up otherwise), then hand the device back to the compositor. */
static void release_dev(keyboard_evdev_t *kbd, int index, const char *reason) {
    kbd_dev_t *dev = &kbd->devs[index];
    for (unsigned code = 0; code <= KEY_MAX; code++) {
        if (!has_bit(dev->held, code)) {
            continue;
        }
        dev->held[code / 8] &= (unsigned char) ~(1u << (code % 8));
        post_key(kbd, linux_key_to_scancode(code), false);
    }
    /* Fails harmlessly with ENODEV when the device is already gone. */
    ioctl(dev->fd, EVIOCGRAB, 0);
    close(dev->fd);
    commons_log_info("Input", "Keyboard evdev: released %s (%s): %s", dev->path, dev->name, reason);
    kbd->ndevs--;
    if (index != kbd->ndevs) {
        kbd->devs[index] = kbd->devs[kbd->ndevs];
    }
}

static void release_all(keyboard_evdev_t *kbd, const char *reason) {
    while (kbd->ndevs > 0) {
        release_dev(kbd, kbd->ndevs - 1, reason);
    }
    /* Nothing is grabbed any more, so SDL's own key events are no copies to drop. */
    kbd->last_event_ticks = 0;
}

static bool node_equal(kbd_node_t a, kbd_node_t b) {
    return a.rdev == b.rdev && a.ino == b.ino;
}

static bool node_in(const kbd_node_t *list, int count, kbd_node_t node) {
    for (int i = 0; i < count; i++) {
        if (node_equal(list[i], node)) {
            return true;
        }
    }
    return false;
}

static bool node_grabbed(const keyboard_evdev_t *kbd, kbd_node_t node) {
    for (int i = 0; i < kbd->ndevs; i++) {
        if (node_equal(kbd->devs[i].node, node)) {
            return true;
        }
    }
    return false;
}

static void node_add(kbd_node_t *list, int *count, kbd_node_t node) {
    if (*count < KBD_EVDEV_MAX_REJECTED && !node_in(list, *count, node)) {
        list[(*count)++] = node;
    }
}

/* Drop entries for nodes that no longer exist, so a new node taking their place is probed. */
static void node_prune(kbd_node_t *list, int *count, const kbd_node_t *present, int npresent) {
    int kept = 0;
    for (int i = 0; i < *count; i++) {
        if (node_in(present, npresent, list[i])) {
            list[kept++] = list[i];
        }
    }
    *count = kept;
}

static bool any_key_down(int fd) {
    unsigned char keys[KBD_EVDEV_KEY_BYTES];
    memset(keys, 0, sizeof(keys));
    if (ioctl(fd, EVIOCGKEY(sizeof(keys)), keys) < 0) {
        return false;
    }
    /* Only keys this reader forwards count: a stray vendor, Fn or button bit that never
     * clears must not keep the keyboard from being taken. */
    for (unsigned code = 0; code <= KEY_MAX; code++) {
        if (has_bit(keys, code) && linux_key_to_scancode(code) != SDL_SCANCODE_UNKNOWN) {
            return true;
        }
    }
    return false;
}

/* A key that is down now was pressed through the compositor. Taking the device would hide
 * its release from the compositor, which would then keep the key down (and repeating). So
 * wait for the keys to be up, for a while; returns true when the grab should be put off. */
static bool defer_for_held_key(keyboard_evdev_t *kbd, const char *path, const char *name) {
    Uint32 now = SDL_GetTicks();
    if (kbd->defer_since == 0) {
        kbd->defer_since = now != 0 ? now : 1;
        commons_log_info("Input", "Keyboard evdev: %s (%s) has a key down, waiting for it to be released",
                         path, name);
    }
    if (SDL_TICKS_PASSED(now, kbd->defer_since + KBD_EVDEV_DEFER_MAX_MS)) {
        commons_log_warn("Input", "Keyboard evdev: %s (%s) still reports a key down, grabbing anyway", path, name);
        return false;
    }
    kbd->retry_soon = true;
    return true;
}

/* Look at /dev/input for keyboards not taken yet. Nodes that are not keyboards are
 * remembered, so each node is only probed once while it exists. Failures that may be
 * temporary (permissions not applied yet to a new node, another reader holding a grab, a key
 * still held down) are retried on the next scan. */
static void scan_keyboards(keyboard_evdev_t *kbd) {
    kbd->retry_soon = false;
    DIR *dir = opendir("/dev/input");
    if (dir == NULL) {
        commons_log_warn("Input", "Keyboard evdev: cannot open /dev/input: %s", strerror(errno));
        return;
    }
    kbd_node_t present[KBD_EVDEV_MAX_REJECTED];
    int npresent = 0;
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        if (strncmp(ent->d_name, "event", 5) != 0) {
            continue;
        }
        char path[64];
        if ((size_t) snprintf(path, sizeof(path), "/dev/input/%s", ent->d_name) >= sizeof(path)) {
            continue;
        }
        struct stat st;
        if (stat(path, &st) != 0 || !S_ISCHR(st.st_mode)) {
            continue;
        }
        kbd_node_t node = {.rdev = st.st_rdev, .ino = st.st_ino};
        if (npresent < KBD_EVDEV_MAX_REJECTED) {
            present[npresent++] = node;
        }
        if (node_grabbed(kbd, node) || node_in(kbd->rejected, kbd->nrejected, node) ||
            kbd->ndevs >= KBD_EVDEV_MAX_FDS) {
            continue;
        }
        bool warned = node_in(kbd->failed, kbd->nfailed, node);
        int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            /* Usually a node we may never read (not a keyboard). A new node can also be
             * briefly root-only until udev applies its permissions, so keep trying. */
            if (!warned) {
                commons_log_debug("Input", "Keyboard evdev: cannot open %s: %s", path, strerror(errno));
            }
            node_add(kbd->failed, &kbd->nfailed, node);
            continue;
        }
        char name[256];
        if (!is_keyboard(fd, name, sizeof(name))) {
            close(fd);
            node_add(kbd->rejected, &kbd->nrejected, node);
            continue;
        }
        /* Checked before grabbing, so waiting for a held key never takes events away from
         * the compositor: even a short grab would swallow a release that lands in it. */
        bool held = any_key_down(fd);
        if (held && defer_for_held_key(kbd, path, name)) {
            close(fd);
            continue;
        }
        if (ioctl(fd, EVIOCGRAB, 1) != 0) {
            if (!warned) {
                commons_log_warn("Input", "Keyboard evdev: EVIOCGRAB failed on %s (%s): %s", path, name,
                                 strerror(errno));
            }
            close(fd);
            node_add(kbd->failed, &kbd->nfailed, node);
            continue;
        }
        /* Checked again for a key pressed between the first check and the grab. (A release
         * landing in that window of a few system calls reaches only us and cannot be handed
         * back to the compositor without uinput.) */
        if (!held && any_key_down(fd) && defer_for_held_key(kbd, path, name)) {
            ioctl(fd, EVIOCGRAB, 0);
            close(fd);
            continue;
        }
        kbd_dev_t *dev = &kbd->devs[kbd->ndevs++];
        SDL_zerop(dev);
        dev->fd = fd;
        dev->node = node;
        SDL_strlcpy(dev->path, path, sizeof(dev->path));
        SDL_strlcpy(dev->name, name, sizeof(dev->name));
        commons_log_info("Input", "Keyboard evdev: grabbed %s (%s)", path, name);
    }
    closedir(dir);

    if (!kbd->retry_soon) {
        kbd->defer_since = 0;
    }
    node_prune(kbd->rejected, &kbd->nrejected, present, npresent);
    node_prune(kbd->failed, &kbd->nfailed, present, npresent);
}

/* Returns false when the device should be dropped (unplugged, switched off, or failing). */
static bool read_dev(keyboard_evdev_t *kbd, kbd_dev_t *dev) {
    for (;;) {
        struct input_event evs[16];
        ssize_t n = read(dev->fd, evs, sizeof(evs));
        if (n > 0) {
            for (size_t j = 0, count = (size_t) n / sizeof(struct input_event); j < count; j++) {
                handle_key_event(kbd, dev, &evs[j]);
            }
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            return true;
        }
        return false;
    }
}

static void drain_wake(keyboard_evdev_t *kbd) {
    char buf[16];
    while (read(kbd->wake[0], buf, sizeof(buf)) > 0) {
    }
}

static void poke(keyboard_evdev_t *kbd) {
    char c = 1;
    /* The pipe is non-blocking: if it is full, the thread is already about to wake up. */
    if (write(kbd->wake[1], &c, 1) < 0 && errno != EAGAIN) {
        commons_log_warn("Input", "Keyboard evdev: cannot wake reader: %s", strerror(errno));
    }
}

static void kbd_unref(keyboard_evdev_t *kbd) {
    if (SDL_AtomicDecRef(&kbd->refs)) {
        close(kbd->wake[0]);
        close(kbd->wake[1]);
        free(kbd);
    }
}

static int keyboard_evdev_thread(void *arg) {
    keyboard_evdev_t *kbd = arg;
    while (SDL_AtomicGet(&kbd->running)) {
        bool active = SDL_AtomicGet(&kbd->active) != 0;
        if (active != kbd->active_applied) {
            kbd->active_applied = active;
            if (active) {
                /* Probe everything again. */
                kbd->nrejected = 0;
                kbd->nfailed = 0;
                kbd->defer_since = 0;
                kbd->last_scan_ticks = 0;
                commons_log_info("Input", "Keyboard evdev: capture on");
            } else {
                release_all(kbd, "capture paused");
                commons_log_info("Input", "Keyboard evdev: capture off");
            }
        }
        Uint32 interval = kbd->retry_soon ? KBD_EVDEV_RETRY_MS : KBD_EVDEV_RESCAN_MS;
        if (active && (kbd->last_scan_ticks == 0 ||
                       SDL_TICKS_PASSED(SDL_GetTicks(), kbd->last_scan_ticks + interval))) {
            scan_keyboards(kbd);
            kbd->last_scan_ticks = SDL_GetTicks();
            if (kbd->last_scan_ticks == 0) {
                kbd->last_scan_ticks = 1;
            }
            interval = kbd->retry_soon ? KBD_EVDEV_RETRY_MS : KBD_EVDEV_RESCAN_MS;
        }

        fd_set set;
        FD_ZERO(&set);
        FD_SET(kbd->wake[0], &set);
        int maxfd = kbd->wake[0];
        for (int i = 0; i < kbd->ndevs; i++) {
            FD_SET(kbd->devs[i].fd, &set);
            if (kbd->devs[i].fd > maxfd) {
                maxfd = kbd->devs[i].fd;
            }
        }
        /* While active, wake up in time for the next scan; otherwise only the wake pipe matters. */
        Uint32 wait_ms = 1000;
        if (active) {
            Uint32 elapsed = SDL_GetTicks() - kbd->last_scan_ticks;
            wait_ms = elapsed >= interval ? 0 : interval - elapsed;
        }
        struct timeval tv = {.tv_sec = (long) (wait_ms / 1000), .tv_usec = (long) (wait_ms % 1000) * 1000};
        int ready = select(maxfd + 1, &set, NULL, NULL, &tv);
        if (ready <= 0 || !SDL_AtomicGet(&kbd->running)) {
            continue;
        }
        if (FD_ISSET(kbd->wake[0], &set)) {
            drain_wake(kbd);
        }
        for (int i = kbd->ndevs - 1; i >= 0; i--) {
            if (!FD_ISSET(kbd->devs[i].fd, &set)) {
                continue;
            }
            if (!read_dev(kbd, &kbd->devs[i])) {
                /* Unplugged or switched off; a later rescan takes it again when it comes back. */
                release_dev(kbd, i, "device gone");
            }
        }
    }
    /* No key ups are posted any more (see post_key); this only hands the devices back. */
    release_all(kbd, "stopped");
    kbd_unref(kbd);
    return 0;
}

keyboard_evdev_t *keyboard_evdev_start(void) {
    keyboard_evdev_t *kbd = calloc(1, sizeof(*kbd));
    if (kbd == NULL) {
        return NULL;
    }
    if (pipe(kbd->wake) != 0) {
        commons_log_error("Input", "Keyboard evdev: cannot create wake pipe: %s", strerror(errno));
        free(kbd);
        return NULL;
    }
    for (int i = 0; i < 2; i++) {
        fcntl(kbd->wake[i], F_SETFL, fcntl(kbd->wake[i], F_GETFL) | O_NONBLOCK);
        fcntl(kbd->wake[i], F_SETFD, FD_CLOEXEC);
    }
    SDL_AtomicSet(&kbd->refs, 2);
    SDL_AtomicSet(&kbd->running, 1);
    SDL_AtomicSet(&kbd->active, 0);
    kbd->thread = SDL_CreateThread(keyboard_evdev_thread, "kbd_evdev", kbd);
    if (kbd->thread == NULL) {
        commons_log_error("Input", "Keyboard evdev: failed to create thread: %s", SDL_GetError());
        close(kbd->wake[0]);
        close(kbd->wake[1]);
        free(kbd);
        return NULL;
    }
    return kbd;
}

void keyboard_evdev_set_active(keyboard_evdev_t *kbd, bool active) {
    if (kbd == NULL) {
        return;
    }
    if (SDL_AtomicSet(&kbd->active, active ? 1 : 0) != (active ? 1 : 0)) {
        poke(kbd);
    }
}

void keyboard_evdev_stop(keyboard_evdev_t *kbd) {
    if (kbd == NULL) {
        return;
    }
    /* This runs from the SDL event filter (session teardown is a bus action), with SDL's event
     * queue locked. Waiting for the reader here could deadlock against an SDL_PushEvent in
     * progress, so the reader is left to finish on its own and frees what it still uses. */
    SDL_Thread *thread = kbd->thread;
    SDL_AtomicSet(&kbd->running, 0);
    poke(kbd);
    SDL_DetachThread(thread);
    kbd_unref(kbd);
}

bool keyboard_evdev_busy(const keyboard_evdev_t *kbd) {
    if (kbd == NULL || kbd->last_event_ticks == 0) {
        return false;
    }
    return (SDL_GetTicks() - kbd->last_event_ticks) < KBD_EVDEV_BUSY_MS;
}

bool keyboard_evdev_is_injected(const SDL_KeyboardEvent *event) {
    return event->keysym.unused == KBD_EVDEV_MARKER;
}
