/*
 * Copied from our lab 2 code + added tp_set
 *
 * Direct register access through /dev/gpiomem: a toggle is one store, so the
 * test point edge lands within a microsecond of the event it marks. (libgpiod
 * would work too, but its API differs between Pi OS releases.)
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/mman.h>
#include <unistd.h>

#include "gpio_tp.h"

/* Word (32-bit) offsets into the BCM2711 GPIO register block:
 *   GPFSELn - 3 bits per pin select its function (001 = output)
 *   GPSET0  - writing 1 to bit N drives pin N high (other pins untouched)
 *   GPCLR0  - writing 1 to bit N drives pin N low
 */
#define GPFSEL0 0
#define GPSET0  7
#define GPCLR0  10
#define GPLEV0  13           /* pin levels, read only */
#define GPIO_PUP_PDN_CNTRL0 57 /* BCM2711: 2 bits per pin, 16 pins per register, 00 = no pull */

static volatile uint32_t *gpio;
static uint32_t level; /* last value we drove, one bit per pin */

int tp_init(const int *pins, int npins)
{
	/* /dev/gpiomem exposes only the GPIO registers, so it works without
	 * root for users in the "gpio" group (unlike /dev/mem).
	 */
	int fd = open("/dev/gpiomem", O_RDWR | O_SYNC);

	if (fd < 0) {
		perror("open /dev/gpiomem (test points disabled)");
		return -1;
	}
	// map the gpio registers into our memory so we can write them directly
	void *map = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);

	close(fd); // the mapping stays valid after closing
	if (map == MAP_FAILED) {
		perror("mmap /dev/gpiomem (test points disabled)");
		return -1;
	}
	gpio = map;

	// make each pin an output and start it low
	for (int i = 0; i < npins; i++) {
		if (pins[i] < 0) {
			continue; /* NO_PIN: not connected on this board */
		}
		/* 10 pins per GPFSEL register, 3 bits each. */
		int reg = GPFSEL0 + pins[i] / 10;
		int shift = (pins[i] % 10) * 3;

		gpio[reg] = (gpio[reg] & ~(7u << shift)) | (1u << shift); /* output */
		gpio[GPCLR0] = 1u << pins[i];
	}
	level = 0;
	return 0;
}

void tp_toggle(int pin)
{
	// test points disabled (tp_init failed), or NO_PIN
	if (!gpio || pin < 0) {
		return;
	}
	/* We remember the level ourselves instead of reading it back, which
	 * saves a register read on the timing path.
	 */
	/* atomic: lab 5 has a second thread (PPS / HZ) driving pins too */
	uint32_t now = __atomic_xor_fetch(&level, 1u << pin, __ATOMIC_RELAXED);

	// write the pin's bit to the set (high) or clear (low) register
	gpio[(now & (1u << pin)) ? GPSET0 : GPCLR0] = 1u << pin;
}

void tp_set(int pin, bool high)
{
	if (!gpio || pin < 0 || ((__atomic_load_n(&level, __ATOMIC_RELAXED) >> pin) & 1u) == (uint32_t)high) {
		return; /* disabled, or already at that level: skip the register write */
	}
	tp_toggle(pin);
}

int tp_input(int pin)
{
	if (!gpio || pin < 0) {
		return -1;
	}
	int reg = GPFSEL0 + pin / 10;
	int shift = (pin % 10) * 3;

	gpio[reg] &= ~(7u << shift); /* 000 = input */
	reg = GPIO_PUP_PDN_CNTRL0 + pin / 16;
	shift = (pin % 16) * 2;
	gpio[reg] &= ~(3u << shift); /* no pull: the board has its own pull-up */
	return 0;
}

int tp_read(int pin)
{
	if (!gpio || pin < 0) {
		return -1;
	}
	return (int)((gpio[GPLEV0] >> pin) & 1u);
}

void tp_release(void)
{
	if (gpio) {
		gpio[GPCLR0] = level; // drive every pin we raised back low
		level = 0;
	}
}
