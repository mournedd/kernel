// SPDX-License-Identifier: GPL-2.0
/* Copyright 2019 Collabora ltd. */

#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/thermal.h>

#include "panfrost_device.h"
#include "panfrost_devfreq.h"

static void panfrost_devfreq_update_utilization(struct panfrost_devfreq *pfdevfreq)
{
	ktime_t now, last;

	now = ktime_get();
	last = pfdevfreq->time_last_update;

	if (pfdevfreq->busy_count > 0)
		pfdevfreq->busy_time += ktime_sub(now, last);
	else
		pfdevfreq->idle_time += ktime_sub(now, last);

	pfdevfreq->time_last_update = now;
}

static int panfrost_devfreq_target(struct device *dev, unsigned long *freq,
				   u32 flags)
{
	struct dev_pm_opp *opp;
	int err;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	err = dev_pm_opp_set_rate(dev, *freq);
	if (err)
		return err;

	return 0;
}

static void panfrost_devfreq_reset(struct panfrost_devfreq *pfdevfreq)
{
	pfdevfreq->busy_time = 0;
	pfdevfreq->idle_time = 0;
	pfdevfreq->time_last_update = ktime_get();
}

static int panfrost_devfreq_get_dev_status(struct device *dev,
					   struct devfreq_dev_status *status)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	unsigned long irqflags;

	status->current_frequency = clk_get_rate(pfdev->clock);

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	status->total_time = ktime_to_ns(ktime_add(pfdevfreq->busy_time,
						   pfdevfreq->idle_time));

	status->busy_time = ktime_to_ns(pfdevfreq->busy_time);

	panfrost_devfreq_reset(pfdevfreq);

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);

	dev_dbg(pfdev->dev, "busy %lu total %lu %lu %% freq %lu MHz\n",
		status->busy_time, status->total_time,
		status->busy_time / (status->total_time / 100),
		status->current_frequency / 1000 / 1000);

	return 0;
}

static struct devfreq_dev_profile panfrost_devfreq_profile = {
	.polling_ms = 50, /* ~3 frames */
	.target = panfrost_devfreq_target,
	.get_dev_status = panfrost_devfreq_get_dev_status,
};

static unsigned long panfrost_devfreq_static_power(struct devfreq *devfreq,
						   unsigned long voltage)
{
	struct panfrost_device *pfdev = dev_get_drvdata(devfreq->dev.parent);
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	const s32 *coefficients = pfdevfreq->temperature_coefficients;
	int temperature = READ_ONCE(pfdevfreq->power_zone->temperature);
	s64 t, t2, t3, scale;
	u64 coefficient, volts_cubed;

	/* Cooling callbacks can run under a thermal zone lock. */
	if (temperature == THERMAL_TEMP_INVALID)
		temperature = 55000;
	t = clamp(temperature, -40000, 125000);
	t2 = div_s64(t * t, 1000);
	t3 = div_s64(t * t2, 1000);
	scale = coefficients[0] * 1000LL + coefficients[1] * t +
		coefficients[2] * t2 + coefficients[3] * t3;
	scale = clamp_t(s64, div_s64(scale, 1000), 0, 10000000);
	coefficient = div_u64((u64)pfdevfreq->static_coefficient * scale,
			      1000000);
	/* The Mali simple model supplies static power in uW/V^3. */
	volts_cubed = div_u64((u64)voltage * voltage, 1000);
	volts_cubed = div_u64(volts_cubed * voltage, 1000);
	return div_u64(coefficient * volts_cubed, 1000000);
}

static int panfrost_devfreq_read_power_model(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	struct device *dev = pfdev->dev;
	struct device_node *model;
	const char *zone_name;
	u32 coefficient;
	int ret;

	if (!IS_ENABLED(CONFIG_DEVFREQ_THERMAL))
		return 0;

	model = of_get_compatible_child(dev->of_node,
					"arm,mali-simple-power-model");
	if (!model) {
		if (!of_property_read_u32(dev->of_node,
					  "dynamic-power-coefficient",
					  &coefficient))
			pfdevfreq->cooling_power.dyn_power_coeff = coefficient;
		return 0;
	}

	ret = of_property_read_u32(model, "dynamic-coefficient", &coefficient);
	if (!ret && !coefficient)
		ret = -EINVAL;
	if (!ret)
		ret = of_property_read_u32(model, "static-coefficient",
					   &pfdevfreq->static_coefficient);
	if (!ret)
		ret = of_property_read_u32_array(model, "ts",
				(u32 *)pfdevfreq->temperature_coefficients, 4);
	if (!ret)
		ret = of_property_read_string(model, "thermal-zone", &zone_name);
	if (!ret) {
		pfdevfreq->power_zone = thermal_zone_get_zone_by_name(zone_name);
		if (IS_ERR(pfdevfreq->power_zone)) {
			ret = PTR_ERR(pfdevfreq->power_zone);
			if (ret == -ENODEV)
				ret = -EPROBE_DEFER;
		}
	}
	of_node_put(model);
	if (ret)
		return dev_err_probe(dev, ret, "invalid GPU power model\n");

	pfdevfreq->cooling_power.dyn_power_coeff = coefficient;
	pfdevfreq->cooling_power.get_static_power = panfrost_devfreq_static_power;
	dev_info(dev, "Mali simple power model: dynamic %u static %u\n",
		 coefficient, pfdevfreq->static_coefficient);
	return 0;
}

int panfrost_devfreq_init(struct panfrost_device *pfdev)
{
	int ret;
	struct dev_pm_opp *opp;
	unsigned long cur_freq;
	struct device *dev = &pfdev->pdev->dev;
	struct devfreq *devfreq;
	struct opp_table *opp_table;
	struct thermal_cooling_device *cooling;
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	opp_table = dev_pm_opp_set_regulators(dev, pfdev->comp->supply_names,
					      pfdev->comp->num_supplies);
	if (IS_ERR(opp_table)) {
		ret = PTR_ERR(opp_table);
		/* Continue if the optional regulator is missing */
		if (ret != -ENODEV) {
			DRM_DEV_ERROR(dev, "Couldn't set OPP regulators\n");
			goto err_fini;
		}
	} else {
		pfdevfreq->regulators_opp_table = opp_table;
	}

	ret = dev_pm_opp_of_add_table(dev);
	if (ret) {
		/* Optional, continue without devfreq */
		if (ret == -ENODEV)
			ret = 0;
		goto err_fini;
	}
	pfdevfreq->opp_of_table_added = true;

	ret = panfrost_devfreq_read_power_model(pfdev);
	if (ret)
		goto err_fini;

	spin_lock_init(&pfdevfreq->lock);

	panfrost_devfreq_reset(pfdevfreq);

	cur_freq = clk_get_rate(pfdev->clock);

	opp = devfreq_recommended_opp(dev, &cur_freq, 0);
	if (IS_ERR(opp)) {
		ret = PTR_ERR(opp);
		goto err_fini;
	}

	panfrost_devfreq_profile.initial_freq = cur_freq;
	dev_pm_opp_put(opp);

	devfreq = devm_devfreq_add_device(dev, &panfrost_devfreq_profile,
					  DEVFREQ_GOV_SIMPLE_ONDEMAND, NULL);
	if (IS_ERR(devfreq)) {
		DRM_DEV_ERROR(dev, "Couldn't initialize GPU devfreq\n");
		ret = PTR_ERR(devfreq);
		goto err_fini;
	}
	pfdevfreq->devfreq = devfreq;

	if (pfdevfreq->cooling_power.dyn_power_coeff)
		cooling = of_devfreq_cooling_register_power(dev->of_node, devfreq,
							   &pfdevfreq->cooling_power);
	else
		cooling = of_devfreq_cooling_register(dev->of_node, devfreq);
	if (IS_ERR(cooling)) {
		if (pfdevfreq->cooling_power.dyn_power_coeff) {
			ret = dev_err_probe(dev, PTR_ERR(cooling),
					    "failed to register cooling device\n");
			goto err_fini;
		}
		DRM_DEV_INFO(dev, "Failed to register cooling device\n");
	} else {
		pfdevfreq->cooling = cooling;
	}

	return 0;

err_fini:
	panfrost_devfreq_fini(pfdev);
	return ret;
}

void panfrost_devfreq_fini(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (pfdevfreq->cooling) {
		devfreq_cooling_unregister(pfdevfreq->cooling);
		pfdevfreq->cooling = NULL;
	}

	if (pfdevfreq->opp_of_table_added) {
		dev_pm_opp_of_remove_table(&pfdev->pdev->dev);
		pfdevfreq->opp_of_table_added = false;
	}

	if (pfdevfreq->regulators_opp_table) {
		dev_pm_opp_put_regulators(pfdevfreq->regulators_opp_table);
		pfdevfreq->regulators_opp_table = NULL;
	}
}

void panfrost_devfreq_resume(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (!pfdevfreq->devfreq)
		return;

	panfrost_devfreq_reset(pfdevfreq);

	devfreq_resume_device(pfdevfreq->devfreq);
}

void panfrost_devfreq_suspend(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (!pfdevfreq->devfreq)
		return;

	devfreq_suspend_device(pfdevfreq->devfreq);
}

void panfrost_devfreq_record_busy(struct panfrost_devfreq *pfdevfreq)
{
	unsigned long irqflags;

	if (!pfdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	pfdevfreq->busy_count++;

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);
}

void panfrost_devfreq_record_idle(struct panfrost_devfreq *pfdevfreq)
{
	unsigned long irqflags;

	if (!pfdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	WARN_ON(--pfdevfreq->busy_count < 0);

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);
}
