// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include <linux/module.h>

#include "qcom_smb5_charge.h"

static const struct smb5_charge_curve curve = {
	.points = {
		{     0, 1000000,  500000, 4300000,  500000 },
		{ 25000, 3000000, 2500000, 4390000, 3000000 },
		{ 50000,  500000,  500000, 4100000,  500000 },
	},
	.count = 3,
	.steps = {
		{ 4100000, 2000000 },
		{ 4200000, 1500000 },
		{ 4300000, 1000000 },
	},
};

static void smb5_curve_test(struct kunit *test)
{
	struct smb5_charge_curve bad = curve;

	KUNIT_EXPECT_TRUE(test, smb5_valid_curve(&curve));
	bad.count = 1;
	KUNIT_EXPECT_FALSE(test, smb5_valid_curve(&bad));
	bad = curve;
	bad.points[1].temp_mc = 0;
	KUNIT_EXPECT_FALSE(test, smb5_valid_curve(&bad));
	bad = curve;
	bad.points[0].taper_ua = 1050000;
	KUNIT_EXPECT_FALSE(test, smb5_valid_curve(&bad));
	bad = curve;
	bad.points[1].fv_uv--;
	KUNIT_EXPECT_FALSE(test, smb5_valid_curve(&bad));
	bad = curve;
	bad.steps[2].fcc_ua = 2000000;
	KUNIT_EXPECT_FALSE(test, smb5_valid_curve(&bad));
}

static void smb5_interpolation_test(struct kunit *test)
{
	struct smb5_setpoint p;

	p = smb5_interpolate_charge(&curve, -1, 0);
	KUNIT_EXPECT_EQ(test, p.fcc_ua, 0);
	p = smb5_interpolate_charge(&curve, 0, 0);
	KUNIT_EXPECT_EQ(test, p.fcc_ua, 1000000);
	p = smb5_interpolate_charge(&curve, 124, 0);
	KUNIT_EXPECT_EQ(test, p.fcc_ua, 1950000);
	KUNIT_EXPECT_EQ(test, p.fv_uv, 4340000);
	KUNIT_EXPECT_EQ(test, p.panel_ua, 1700000);
	p = smb5_interpolate_charge(&curve, 125, 1);
	KUNIT_EXPECT_EQ(test, p.fcc_ua, 1500000);
	p = smb5_interpolate_charge(&curve, 250, 3);
	KUNIT_EXPECT_EQ(test, p.fcc_ua, 1000000);
	p = smb5_interpolate_charge(&curve, 499, 0);
	KUNIT_EXPECT_EQ(test, p.fcc_ua, 500000);
	p = smb5_interpolate_charge(&curve, 500, 0);
	KUNIT_EXPECT_EQ(test, p.fcc_ua, 0);
}

static void smb5_stage_test(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, smb5_charge_stage(&curve, 0, 4300000), 3);
	KUNIT_EXPECT_EQ(test, smb5_charge_stage(&curve, 3, 4260000), 3);
	KUNIT_EXPECT_EQ(test, smb5_charge_stage(&curve, 3, 4259999), 2);
	KUNIT_EXPECT_EQ(test, smb5_charge_stage(&curve, 3, 4000000), 0);
}

static void smb5_connector_rise_test(struct kunit *test)
{
	struct smb5_connector_history h = {};

	KUNIT_EXPECT_FALSE(test,
			   smb5_connector_rising(&h, 37000, 0));
	KUNIT_EXPECT_FALSE(test,
			   smb5_connector_rising(&h, 37000, 1000));
	KUNIT_EXPECT_TRUE(test,
			  smb5_connector_rising(&h, 41000, 2000));
	KUNIT_EXPECT_FALSE(test,
			   smb5_connector_rising(&h, 44000, 3501));
	KUNIT_EXPECT_TRUE(test,
			  smb5_connector_rising(&h, 47000, 5001));
}

static void smb5_connector_limit_test(struct kunit *test)
{
	unsigned int ua;

	ua = smb5_connector_limit(50000, 45000, 3000000, UINT_MAX);
	KUNIT_EXPECT_EQ(test, ua, 1850000);
	ua = smb5_connector_limit(43000, 45000, 3000000, ua);
	KUNIT_EXPECT_EQ(test, ua, 1850000);
	ua = smb5_connector_limit(42999, 45000, 3000000, ua);
	KUNIT_EXPECT_EQ(test, ua, UINT_MAX);
	ua = smb5_connector_limit(57000, 45000, 3000000, ua);
	KUNIT_EXPECT_EQ(test, ua, 500000);
}

static void smb5_pps_test(struct kunit *test)
{
	static const struct smb5_pps_case {
		unsigned int vbat_uv, fcc_ua, input_ua;
		unsigned int requested_mv, vbus_uv, target_mv;
	} cases[] = {
		{ 4000000, 2700000, 2500000, 4800, 4800000, 4840 },
		{ 4300000, 3000000, 3000000, 4800, 4775000, 4940 },
		{ 4380000, 3000000, 3000000, 5000, 5000000, 5000 },
		{ 3800000, 2000000, 3000000, 5000, 5000000, 4900 },
		{ 3800000, 2000000, 3000000, 4900, 4900000, 4800 },
		{ 3800000, 2000000,       0, 4900, 4900000, 5000 },
	};
	unsigned int i, mv;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		const struct smb5_pps_case *c = &cases[i];

		mv = smb5_pps_target_mv(c->vbat_uv, c->fcc_ua,
					c->input_ua, c->requested_mv,
					c->vbus_uv);
		KUNIT_EXPECT_EQ_MSG(test, mv, c->target_mv,
				    "case %u", i);
	}
}

static struct kunit_case smb5_charge_cases[] = {
	KUNIT_CASE(smb5_curve_test),
	KUNIT_CASE(smb5_interpolation_test),
	KUNIT_CASE(smb5_stage_test),
	KUNIT_CASE(smb5_connector_rise_test),
	KUNIT_CASE(smb5_connector_limit_test),
	KUNIT_CASE(smb5_pps_test),
	{}
};

static struct kunit_suite smb5_charge_suite = {
	.name = "qcom-smb5-charge",
	.test_cases = smb5_charge_cases,
};

kunit_test_suite(smb5_charge_suite);

MODULE_DESCRIPTION("KUnit tests for Qualcomm SMB5 charging");
MODULE_LICENSE("GPL");
