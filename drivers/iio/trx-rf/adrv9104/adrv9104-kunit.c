// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the ADRV9104 device-profile JSON parser/serialiser.
 *
 * The single round-trip test loads the profile firmware exactly the way probe()
 * does (adrv9104_profile_load()), serialises it back to compact JSON and
 * compares against the (normalised) source. It is meant to be run after an SDK
 * bump: drop the newly generated profile at
 * /lib/firmware/adrv9104/adrv9104_profile.json (or bake it in via CONFIG_EXTRA_FIRMWARE
 * for kunit_tool) and run the test.
 *
 *   - load fails ("unknown key '<X>'..." in dmesg) -> the SDK added/renamed a
 *     field; add a schema entry for <X>.
 *   - round-trip mismatch -> a field is mishandled or was removed.
 *   - pass -> the parser/serialiser already cover the new SDK.
 */

#include <kunit/device.h>
#include <kunit/test.h>

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "adrv9104.h"
#include "adrv9104-profile.h"

/*
 * Normalise a Configurator JSON blob in place to the compact form the serialiser emits: drop
 * insignificant whitespace (outside strings) and the top-level "Version" member, which is not
 * serialised. "Version" is assumed to have a string value and not to be the first member (the
 * Configurator writes it last). If it ever is the first one, it stays in place and the round-trip
 * comparison fails, so that the assumption can be revisited. Only call this on a successfully
 * parsed profile.
 */
static void adrv9104_kunit_normalize(char *buf)
{
	static const char version[] = ",\"Version\":\"";
	bool in_str = false;
	char *r, *w, *ver, *end;

	/* r reads every character, w writes back only the ones to keep */
	for (r = buf, w = buf; *r; r++) {
		if (*r == '"')
			in_str = !in_str;
		if (!in_str && (*r == ' ' || *r == '\t' || *r == '\n' || *r == '\r'))
			continue;

		*w++ = *r;
	}
	*w = '\0';

	ver = strstr(buf, version);
	if (!ver)
		return;

	/* The profile was parsed, so the value has its closing quote */
	end = strchr(ver + strlen(version), '"') + 1;
	memmove(ver, end, strlen(end) + 1);
}

static void adrv9104_profile_roundtrip_test(struct kunit *test)
{
	const struct firmware *fw;
	struct adrv9104_rf_phy *phy;
	struct device *dev;
	char *want, *got;
	int n, ret;

	dev = kunit_device_register(test, "adrv9104-profile");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	ret = request_firmware(&fw, ADRV9104_PROFILE_DEFAULT_NAME, dev);
	if (ret == -ENOENT)
		kunit_skip(test, "no '%s'; provide one via /lib/firmware or CONFIG_EXTRA_FIRMWARE",
			   ADRV9104_PROFILE_DEFAULT_NAME);
	KUNIT_ASSERT_EQ(test, ret, 0);

	/* Keep a copy of the source, then release the firmware. */
	want = kunit_kzalloc(test, fw->size + 1, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, want);
	memcpy(want, fw->data, fw->size);
	release_firmware(fw);

	phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, phy);
	phy->dev = dev;

	/* Parse the profile the way probe() does. */
	ret = adrv9104_profile_load(phy);
	KUNIT_ASSERT_EQ(test, ret, 0);

	adrv9104_kunit_normalize(want);

	/* Serialise it back and compare against the normalised source. */
	got = kunit_kzalloc(test, ADRV9104_PROFILE_MAX_SZ, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, got);
	n = adrv9104_profile_serialize(phy, got, ADRV9104_PROFILE_MAX_SZ);
	KUNIT_ASSERT_GE(test, n, 0);

	KUNIT_EXPECT_STREQ(test, got, want);
}

static struct kunit_case adrv9104_profile_test_cases[] = {
	KUNIT_CASE(adrv9104_profile_roundtrip_test),
	{ }
};

static struct kunit_suite adrv9104_profile_test_suite = {
	.name = "adrv9104_profile",
	.test_cases = adrv9104_profile_test_cases,
};
kunit_test_suite(adrv9104_profile_test_suite);

MODULE_IMPORT_NS(EXPORTED_FOR_KUNIT_TESTING);
MODULE_DESCRIPTION("KUnit tests for the ADRV9104 device profile parser");
MODULE_LICENSE("GPL");
