// SPDX-License-Identifier: GPL-2.0
/*
 * Power off for the Samsung Exynos 9810
 *
 * The firmware implements PSCI 0.1, which has no call to turn the system off.
 * The PMIC keeps the system powered for as long as the PMU drives PS_HOLD high,
 * so this ends with letting go of it. The sequence follows the Samsung 4.9
 * driver (drivers/staging/samsung/sec_reboot.c):
 *
 * - The PMIC starts again right away while the power key is down, or with a
 *   charger attached. Wait for the key, and restart into the charging mode of
 *   the boot loader for the charger.
 * - Tell the APM firmware to stop, as it talks to the PMIC on its own.
 */

#include <dt-bindings/gpio/gpio.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/init.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos9810-acpm.h>
#include <linux/string.h>

#define PMU_INFORM2			0x0808
#define PMU_PS_HOLD_CONTROL		0x330c
#define PS_HOLD_OUTPUT_HIGH		BIT(8)

/* INFORM2: anything but the "reset" magic lets S-Boot enter its charging mode */
#define SEC_POWER_OFF			0

#define KEY_POLL_MS			50
#define KEY_TIMEOUT_MS			10000
#define PS_HOLD_TRIES			5

struct exynos9810_poweroff {
	struct device *dev;
	struct regmap *pmu;
	struct exynos9810_acpm *acpm;
	unsigned int acpm_channel;
	struct gpio_device *key_gdev;
	struct gpio_desc *key;
	bool key_active_low;
	bool charger_online;
	struct notifier_block reboot_nb;
};

/* Started by the boot loader only to charge the battery */
static bool charging_mode;

static int __init exynos9810_poweroff_boot_mode(char *str)
{
	charging_mode = !strncmp(str, "charger", 7);

	return 1;
}
__setup("androidboot.mode=", exynos9810_poweroff_boot_mode);

/* The charger is behind I2C, which is gone by the time of the power off */
static int exynos9810_poweroff_notify(struct notifier_block *nb,
				      unsigned long action, void *data)
{
	struct exynos9810_poweroff *po =
		container_of(nb, struct exynos9810_poweroff, reboot_nb);

	if (action == SYS_POWER_OFF)
		po->charger_online = power_supply_is_system_supplied() > 0;

	return NOTIFY_DONE;
}

static bool exynos9810_power_key_down(struct exynos9810_poweroff *po)
{
	return !!gpiod_get_raw_value(po->key) != po->key_active_low;
}

static void exynos9810_restart_to_charge(struct exynos9810_poweroff *po)
{
	regmap_write(po->pmu, PMU_INFORM2, SEC_POWER_OFF);
	do_kernel_restart(NULL);
}

/* Runs on the last CPU, with interrupts off */
static int exynos9810_do_poweroff(struct sys_off_data *data)
{
	struct exynos9810_poweroff *po = data->cb_data;
	unsigned int i;

	/* In charging mode the charger may well be what the user gave up on */
	if (po->charger_online && !charging_mode) {
		dev_emerg(po->dev, "charger connected, restarting to charge\n");
		exynos9810_restart_to_charge(po);
	}

	for (i = 0; exynos9810_power_key_down(po) && i < KEY_TIMEOUT_MS / KEY_POLL_MS; i++)
		mdelay(KEY_POLL_MS);

	if (exynos9810_acpm_stop_atomic(po->acpm, po->acpm_channel))
		dev_emerg(po->dev, "the APM firmware did not stop\n");

	for (i = 0; i < PS_HOLD_TRIES; i++) {
		dev_emerg(po->dev, "releasing PS_HOLD\n");
		regmap_clear_bits(po->pmu, PMU_PS_HOLD_CONTROL, PS_HOLD_OUTPUT_HIGH);
		mdelay(1000);
	}

	/* A restart is better than a phone that looks off and drains the battery */
	dev_emerg(po->dev, "still powered, restarting\n");
	exynos9810_restart_to_charge(po);

	return NOTIFY_DONE;
}

static void exynos9810_poweroff_put_key(void *data)
{
	gpio_device_put(data);
}

/*
 * The line belongs to gpio-keys, which needs it to itself for its interrupt.
 * All that is needed here is its level, once gpio-keys is shut down.
 */
static int exynos9810_poweroff_get_key(struct exynos9810_poweroff *po)
{
	struct device_node *key __free(device_node) =
		of_parse_phandle(po->dev->of_node, "samsung,power-key", 0);
	struct of_phandle_args args;
	int ret;

	if (!key)
		return -EINVAL;

	ret = of_parse_phandle_with_args(key, "gpios", "#gpio-cells", 0, &args);
	if (ret)
		return ret;

	po->key_gdev = gpio_device_find_by_fwnode(of_fwnode_handle(args.np));
	of_node_put(args.np);
	if (!po->key_gdev)
		return -EPROBE_DEFER;

	ret = devm_add_action_or_reset(po->dev, exynos9810_poweroff_put_key,
				       po->key_gdev);
	if (ret)
		return ret;

	po->key = gpio_device_get_desc(po->key_gdev, args.args[0]);
	if (IS_ERR(po->key))
		return PTR_ERR(po->key);
	po->key_active_low = args.args[1] & GPIO_ACTIVE_LOW;

	return 0;
}

static int exynos9810_poweroff_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos9810_poweroff *po;
	int ret;

	po = devm_kzalloc(dev, sizeof(*po), GFP_KERNEL);
	if (!po)
		return -ENOMEM;
	po->dev = dev;

	po->pmu = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(po->pmu))
		return dev_err_probe(dev, PTR_ERR(po->pmu), "cannot get the PMU\n");

	po->acpm = exynos9810_acpm_get(dev->of_node, &po->acpm_channel);
	if (IS_ERR(po->acpm))
		return dev_err_probe(dev, PTR_ERR(po->acpm), "cannot get ACPM\n");

	ret = exynos9810_poweroff_get_key(po);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get the power key\n");

	po->reboot_nb.notifier_call = exynos9810_poweroff_notify;
	ret = devm_register_reboot_notifier(dev, &po->reboot_nb);
	if (ret)
		return ret;

	return devm_register_sys_off_handler(dev, SYS_OFF_MODE_POWER_OFF,
					     SYS_OFF_PRIO_DEFAULT,
					     exynos9810_do_poweroff, po);
}

static const struct of_device_id exynos9810_poweroff_of_match[] = {
	{ .compatible = "samsung,exynos9810-poweroff" },
	{ }
};

static struct platform_driver exynos9810_poweroff_driver = {
	.probe = exynos9810_poweroff_probe,
	.driver = {
		.name = "exynos9810-poweroff",
		.of_match_table = exynos9810_poweroff_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(exynos9810_poweroff_driver);
