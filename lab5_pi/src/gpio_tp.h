// Copies from our lab 2 code + added tp_set
/* Scope test points on the Pi, driven through /dev/gpiomem (BCM2711). */
#ifndef GPIO_TP_H
#define GPIO_TP_H

#include <stdbool.h>

/* Returns 0 on success; on failure tp_toggle() and tp_set() become no-ops.
 * A pin < 0 (NO_PIN) is skipped everywhere: not connected on this board. */
int tp_init(const int *pins, int npins);
void tp_toggle(int pin);          /* edge marker for scope timing */
void tp_set(int pin, bool high);  /* level output: status LEDs, ERR */
void tp_release(void);

/* Inputs (call after tp_init): make pin an input with no internal pull (BCM2711), and read it.
 * tp_read() returns 0/1, or -1 if the pin is NO_PIN or GPIO access failed. */
int tp_input(int pin);
int tp_read(int pin);

#endif /* GPIO_TP_H */
