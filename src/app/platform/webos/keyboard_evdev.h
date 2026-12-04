#pragma once

/**
 * Exclusive (EVIOCGRAB) access to physical keyboards on webOS.
 *
 * The webOS compositor keeps some keyboard keys for itself (the super key opens the
 * home screen, for example), whatever access policy the app asks for. Grabbing the
 * /dev/input/event* node takes the keyboard away from the compositor entirely.
 *
 * Keys read from the grabbed node are posted back to the SDL event queue as regular
 * SDL_KEYDOWN / SDL_KEYUP events, so they go through the same path as any other key:
 * special key combos, the streaming overlay, and the system key capture setting all
 * keep working. The Magic Remote and other LG built-in devices are never grabbed.
 *
 * Keyboards are only held while capture is active (see keyboard_evdev_set_active), and
 * /dev/input is rescanned meanwhile so keyboards that connect or reconnect mid-stream are
 * taken as well. Switching capture off hands every keyboard back to the compositor and
 * posts key ups for keys that were still held.
 */

#include <stdbool.h>

#include <SDL_events.h>

typedef struct keyboard_evdev_t keyboard_evdev_t;

/** Start the reader thread, with capture off. Returns NULL if the thread cannot be started. */
keyboard_evdev_t *keyboard_evdev_start(void);

/** Turn capture on (grab physical keyboards, keep looking for new ones) or off (release them). Accepts NULL. */
void keyboard_evdev_set_active(keyboard_evdev_t *kbd, bool active);

/** Stop the reader thread; it releases the grabbed keyboards as it exits, without waiting for it. Accepts NULL. */
void keyboard_evdev_stop(keyboard_evdev_t *kbd);

/** True if a grabbed keyboard produced a key recently. Accepts NULL. */
bool keyboard_evdev_busy(const keyboard_evdev_t *kbd);

/** True if this event was posted by the grabbed keyboard reader rather than by SDL. */
bool keyboard_evdev_is_injected(const SDL_KeyboardEvent *event);
