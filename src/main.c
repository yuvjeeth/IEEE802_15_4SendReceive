#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define BLINK_PERIOD_MS 500

static const struct gpio_dt_spec leds[] = {
	GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios),
	GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios),
	GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios),
	GPIO_DT_SPEC_GET(DT_ALIAS(led3), gpios),
};

static struct k_timer blink_timer;
static struct k_work blink_work;

static void blink_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
		int ret = gpio_pin_toggle_dt(&leds[i]);

		if (ret != 0) {
			LOG_ERR("LED alias %u toggle failed: %d",
				(unsigned int)i, ret);
		}
	}
}

static void blink_timer_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_work_submit(&blink_work);
}

int main(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
		int ret;

		if (!gpio_is_ready_dt(&leds[i])) {
			LOG_ERR("LED alias %u GPIO controller is not ready",
				(unsigned int)i);
			return 0;
		}

		ret = gpio_pin_configure_dt(&leds[i], GPIO_OUTPUT_INACTIVE);
		if (ret != 0) {
			LOG_ERR("LED alias %u configuration failed: %d",
				(unsigned int)i, ret);
			return 0;
		}
	}

	k_work_init(&blink_work, blink_work_handler);
	k_timer_init(&blink_timer, blink_timer_handler, NULL);
	k_timer_start(&blink_timer,
		      K_MSEC(BLINK_PERIOD_MS),
		      K_MSEC(BLINK_PERIOD_MS));

	LOG_INF("Timer-driven blink started for %u LEDs; period=%d ms",
		(unsigned int)ARRAY_SIZE(leds), BLINK_PERIOD_MS);

	while (1) {
		k_sleep(K_SECONDS(10));
	}

	return 0;
}