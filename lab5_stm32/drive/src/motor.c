/**
 * @file motor.c
 * @brief High-priority motor thread. It is the ONLY code that touches the
 *        L298N pins / PWM. It wakes on:
 *          - a new CTRL command   (motor_on_ctrl)  -> brake at once (R2.2)
 *          - a zone state change  (motor_kick)     -> brake at once
 *          - a new duty from PID  (motor_set_duty) -> apply it
 *        The PID loop lives in pid.c at a lower priority.
 *
 * On the Lab 4 PCB (pcb_rear.overlay has arm-gpios) the L298 EN pins are PWM AND RUN_A/B, where
 * RUN comes from two flip-flops set by a rising edge on MOTOR_ARM and cleared by overcurrent or
 * reset (DISABLED_A/B read high). This thread arms them ~100 ms after boot and re-arms a tripped
 * channel only while the commanded speed is 0. The Nucleo build has no arm-gpios and skips this.
 *
 * L298N truth table, per motor:
 *   EN low              -> coast (motor free-wheels)
 *   EN high, IN1 != IN2 -> drive (which one is high sets direction)
 *   EN high, IN1 == IN2 -> dynamic brake (motor terminals shorted together)
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/atomic.h>

#include "config.h"
#include "motor.h"
#include "zone.h"

#define USER DT_PATH(zephyr_user)

static const struct pwm_dt_spec en[2] = {
	PWM_DT_SPEC_GET_BY_IDX(USER, 0),
	PWM_DT_SPEC_GET_BY_IDX(USER, 1),
};
static const struct gpio_dt_spec in[4] = {
	GPIO_DT_SPEC_GET_BY_IDX(USER, motor_dir_gpios, 0),   /* IN1 */
	GPIO_DT_SPEC_GET_BY_IDX(USER, motor_dir_gpios, 1),   /* IN2 */
	GPIO_DT_SPEC_GET_BY_IDX(USER, motor_dir_gpios, 2),   /* IN3 */
	GPIO_DT_SPEC_GET_BY_IDX(USER, motor_dir_gpios, 3),   /* IN4 */
};
static const bool invert[2] = { MOTOR_L_INVERT, MOTOR_R_INVERT };

/* PWM_SET test point: toggled right after a new command is applied, so the
 * scope shows CMD_RX -> PWM_SET = software response time for R2.1. */
static const struct gpio_dt_spec tp_pwm_set = GPIO_DT_SPEC_GET(USER, pwmset_gpios);

#if DT_NODE_HAS_PROP(USER, arm_gpios)
#define HAVE_ARM 1
#define ARM_BOOT_DELAY_MS 100  /* first arming, after the board has settled */
#define REARM_MIN_GAP_MS  1000 /* don't hammer a channel that keeps tripping */

static const struct gpio_dt_spec arm = GPIO_DT_SPEC_GET(USER, arm_gpios);
static const struct gpio_dt_spec disabled[2] = {
	GPIO_DT_SPEC_GET_BY_IDX(USER, disabled_gpios, 0),   /* DISABLED_A */
	GPIO_DT_SPEC_GET_BY_IDX(USER, disabled_gpios, 1),   /* DISABLED_B */
};
#endif

static struct k_spinlock cmd_lock;
static struct motor_cmd cmd;          /* guarded by cmd_lock */
static atomic_t duty_req;             /* written by PID, read by motor thread */
static K_SEM_DEFINE(motor_sem, 0, 1);

/* ---------- shared-state API ---------- */

void motor_on_ctrl(const struct can_ctrl *c)
{
	k_spinlock_key_t key = k_spin_lock(&cmd_lock);

	cmd.valid = true;
	cmd.throttle = c->throttle;
	cmd.brake = c->brake;
	cmd.seq++;
	k_spin_unlock(&cmd_lock, key);
	k_sem_give(&motor_sem);
}

void motor_kick(void)
{
	k_sem_give(&motor_sem);
}

void motor_set_duty(uint16_t duty)
{
	atomic_set(&duty_req, duty);
	k_sem_give(&motor_sem);
}

void motor_get_cmd(struct motor_cmd *out)
{
	k_spinlock_key_t key = k_spin_lock(&cmd_lock);

	*out = cmd;
	k_spin_unlock(&cmd_lock, key);
}

/* ---------- PCB motor arming ---------- */

#ifdef HAVE_ARM
/* MOTOR_ARM low, then high: the rising edge sets RUN_A and RUN_B. Left high afterwards. */
static void arm_pulse(void)
{
	gpio_pin_set_dt(&arm, 0);
	k_busy_wait(5);
	gpio_pin_set_dt(&arm, 1);
}

/* Called every pass of the motor thread. speed_zero: the latest command asks for no motion. */
static void arm_poll(bool speed_zero)
{
	static bool armed_once, was_off[2];
	static int64_t last_arm;
	int64_t now = k_uptime_get();
	bool off[2];

	for (int s = 0; s < 2; s++) {
		off[s] = gpio_pin_get_dt(&disabled[s]) > 0;
		if (armed_once && off[s] && !was_off[s]) {
			printk("motor: channel %c TRIPPED (DISABLED_%c high)\n", 'A' + s, 'A' + s);
		}
		was_off[s] = off[s];
	}

	/* never arm while the latest command asks for motion (e.g. stale throttle in failure mode) */
	if (!speed_zero) {
		return;
	}
	if (!armed_once) {
		if (now < ARM_BOOT_DELAY_MS) {
			return;
		}
		arm_pulse();
		armed_once = true;
		last_arm = now;
		printk("motor: armed at boot; DISABLED_A %d, DISABLED_B %d\n",
		       gpio_pin_get_dt(&disabled[0]), gpio_pin_get_dt(&disabled[1]));
		return;
	}
	if ((off[0] || off[1]) && now - last_arm >= REARM_MIN_GAP_MS) {
		arm_pulse();
		last_arm = now;
		printk("motor: re-armed (channel%s%s was off, speed 0); DISABLED_A %d, DISABLED_B %d\n",
		       off[0] ? " A" : "", off[1] ? " B" : "", gpio_pin_get_dt(&disabled[0]),
		       gpio_pin_get_dt(&disabled[1]));
	}
}
#endif

/* ---------- motor thread (higher priority than PID) ---------- */

static void motor_thread(void *p1, void *p2, void *p3)
{
	uint8_t pwm_set_seq = 0;

	for (;;) {
		/* Timeout keeps the watchdog check-in alive even if nothing arrives. */
		k_sem_take(&motor_sem, K_MSEC(HB_PERIOD_MS));
		zone_wdt_checkin(WDT_MOTOR);

		struct motor_cmd c;

		motor_get_cmd(&c);

		/* Safe state on fault or no command yet; brake beats throttle. */
		if (zone_state() != ZONE_NORMAL || !c.valid || c.brake > 0) {
			motor_brake();
		} else {
			uint16_t duty = (uint16_t)atomic_get(&duty_req);

			motor_forward(duty);   /* duty 0 -> coast */
		}

#ifdef HAVE_ARM
		arm_poll(!c.valid || c.brake > 0 || c.throttle == 0);
#endif
		if (c.seq != pwm_set_seq) {
			gpio_pin_toggle_dt(&tp_pwm_set);
			pwm_set_seq = c.seq;
		}
	}
}

K_THREAD_DEFINE(motor_tid, STACK_SZ, motor_thread, NULL, NULL, NULL, PRIO_MOTOR, 0,
		SYS_FOREVER_MS);

int motor_init(void)
{
	for (int i = 0; i < 4; i++) {
		gpio_pin_configure_dt(&in[i], GPIO_OUTPUT_INACTIVE);
	}
	gpio_pin_configure_dt(&tp_pwm_set, GPIO_OUTPUT_INACTIVE);
#ifdef HAVE_ARM
	gpio_pin_configure_dt(&arm, GPIO_OUTPUT_INACTIVE);   /* MOTOR_ARM low: not armed yet */
	gpio_pin_configure_dt(&disabled[0], GPIO_INPUT);     /* driven by the flip-flops, no pull */
	gpio_pin_configure_dt(&disabled[1], GPIO_INPUT);
#endif
	motor_brake();   /* start in a safe, stopped state */
	k_thread_start(motor_tid);
	return 0;
}

/* ---------- low-level outputs ---------- */

void motor_forward(uint16_t duty)
{
	if (duty > DUTY_MAX) {
		duty = DUTY_MAX;
	}
	for (int s = 0; s < 2; s++) {
		gpio_pin_set_dt(&in[2 * s],     invert[s] ? 0 : 1);
		gpio_pin_set_dt(&in[2 * s + 1], invert[s] ? 1 : 0);
		pwm_set_pulse_dt(&en[s], (uint32_t)((uint64_t)en[s].period * duty / DUTY_MAX));
	}
}

void motor_brake(void)
{
	/* 1. Both IN pins LOW: IN1 == IN2, so the bridge shorts the motor.
	 *    Set these FIRST so the motor stops being driven immediately. */
	for (int i = 0; i < 4; i++) {
		gpio_pin_set_dt(&in[i], 0);
	}
	/* 2. EN held fully ON (100 %, no PWM). With EN low the motor would
	 *    coast instead; with PWM it would alternate brake/coast. */
	for (int s = 0; s < 2; s++) {
		pwm_set_pulse_dt(&en[s], en[s].period);
	}
}