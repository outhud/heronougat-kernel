// SPDX-License-Identifier: GPL-2.0-only
/* sound/arm/msm7k/msm7k-card.c - ALSA card for the MSM7x00A ADSP audio (HTC Hero, AMSS 6355)
 *
 * One card "MSM7K", PCM device 0 with one playback and one capture substream, and mixer controls
 * that map onto the modem's SND service:
 *   "Audio Route"          enum   SND_SET_DEVICE(endpoint id)  (Handset, Speaker, Headset, ...)
 *   "Voice Volume"         0..5   SND_SET_VOLUME(endpoint, VOICE, n): the voice-call level (12b: media
 *                                 playback level does not change with it; AMSS range 0..5)
 *   "Voice Playback Switch" bool  SND_SET_DEVICE ear_mute (inverted): voice-call downlink only
 *   "Voice Capture Switch"  bool  SND_SET_DEVICE mic_mute (inverted): voice-call uplink (12b b2:
 *                                 media playback and AUDREC recording still run when muted)
 *   "PCM Playback Volume"  0..8192 AUDPP host-PCM object volume (0x2000 = unity)
 * /proc/asound/MSM7K/msm7k shows ADSP, stream and RPC counters.
 * The modem's acoustic table (firmware msm7k_acoustic.bin, see msm7k-acoustic.c) is loaded after
 * the card registers; msm7k_audio.acoustic_reload=1 loads it again (reads back the load count).
 *
 * Off by default: nothing talks to the modem unless msm7k_audio.enable=1 (cmdline). The board data
 * is the DT node "qcom,msm7x00a-adsp-audio": reg = the AD5 window, interrupts = INT_ADSP_A9_A11,
 * qcom,snd-endpoint-names / qcom,snd-endpoint-ids = the AMSS SND devices behind "Audio Route",
 * qcom,default-endpoint = index of the route set at bring-up (3.4: board-hero-audio.c).
 * Debug knob (off by default): msm7k_audio.selftest=N (write, as root) runs N AUDMGR + AUDPP
 * enable/disable cycles with no data (stage 12a; with selftest_audplay=1 AUDPLAY0TASK is taken and
 * enabled first, as stock does for MP3); reading it gives "ok/run".
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/dma-mapping.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/control.h>
#include <sound/info.h>
#include <sound/initval.h>
#include "msm7k.h"
#include "msm7k-pcm.h"

static int enable;
module_param(enable, int, 0444);
MODULE_PARM_DESC(enable, "1 = bring up the ADSP audio card (talks to the modem); default 0");
int msm7k_audio_debug;
module_param_named(debug, msm7k_audio_debug, int, 0644);
static int init_route_volume = 2;	/* low by default (ears) */
module_param(init_route_volume, int, 0444);
static int acoustic_boot = 1;	/* request msm7k_acoustic.bin at bring-up (0: only on acoustic_reload) */
module_param(acoustic_boot, int, 0444);

static struct msm7k_card *the_card;
static struct delayed_work init_work;
static int init_tries;

/* ---------------- mixer ---------------- */
static int apply_route(struct msm7k_card *c)
{
	const struct msm7k_snd_endpoint *ep = &c->pd->endpoints[c->route];
	int rc = msm7k_snd_set_device(ep->id, c->rx_mute, c->tx_mute);
	if (!rc)
		rc = msm7k_snd_set_volume(ep->id, RPC_SND_METHOD_VOICE, c->route_volume);
	return rc;
}

static int route_info(struct snd_kcontrol *k, struct snd_ctl_elem_info *u)
{
	struct msm7k_card *c = snd_kcontrol_chip(k);
	u->type = SNDRV_CTL_ELEM_TYPE_ENUMERATED;
	u->count = 1;
	u->value.enumerated.items = c->pd->num_endpoints;
	if (u->value.enumerated.item >= c->pd->num_endpoints)
		u->value.enumerated.item = c->pd->num_endpoints - 1;
	strscpy(u->value.enumerated.name, c->pd->endpoints[u->value.enumerated.item].name,
		sizeof(u->value.enumerated.name));
	return 0;
}
static int route_get(struct snd_kcontrol *k, struct snd_ctl_elem_value *u)
{
	struct msm7k_card *c = snd_kcontrol_chip(k);
	u->value.enumerated.item[0] = c->route;
	return 0;
}
static int route_put(struct snd_kcontrol *k, struct snd_ctl_elem_value *u)
{
	struct msm7k_card *c = snd_kcontrol_chip(k);
	unsigned v = u->value.enumerated.item[0];
	int rc, changed;
	if (v >= c->pd->num_endpoints)
		return -EINVAL;
	mutex_lock(&c->ctl_lock);
	changed = v != c->route;
	c->route = v;
	rc = apply_route(c);
	mutex_unlock(&c->ctl_lock);
	return rc ? rc : changed;
}

/* private_value: 0 route volume, 1 playback switch, 2 capture switch, 3 pcm volume */
static int int_info(struct snd_kcontrol *k, struct snd_ctl_elem_info *u)
{
	int w = k->private_value;
	u->type = (w == 1 || w == 2) ? SNDRV_CTL_ELEM_TYPE_BOOLEAN : SNDRV_CTL_ELEM_TYPE_INTEGER;
	u->count = 1;
	u->value.integer.min = 0;
	u->value.integer.max = w == 0 ? 5 : w == 3 ? 8192 : 1;
	return 0;
}
static int int_get(struct snd_kcontrol *k, struct snd_ctl_elem_value *u)
{
	struct msm7k_card *c = snd_kcontrol_chip(k);
	switch (k->private_value) {
	case 0: u->value.integer.value[0] = c->route_volume; break;
	case 1: u->value.integer.value[0] = !c->rx_mute; break;
	case 2: u->value.integer.value[0] = !c->tx_mute; break;
	case 3: u->value.integer.value[0] = c->pb.volume; break;
	}
	return 0;
}
static int int_put(struct snd_kcontrol *k, struct snd_ctl_elem_value *u)
{
	struct msm7k_card *c = snd_kcontrol_chip(k);
	long v = u->value.integer.value[0];
	int rc = 0, changed = 0;

	mutex_lock(&c->ctl_lock);
	switch (k->private_value) {
	case 0:
		if (v < 0 || v > 5) { rc = -EINVAL; break; }
		changed = v != c->route_volume;
		c->route_volume = v;
		rc = msm7k_snd_set_volume(c->pd->endpoints[c->route].id, RPC_SND_METHOD_VOICE, v);
		break;
	case 1:
		changed = (!v) != c->rx_mute;
		c->rx_mute = !v;
		rc = apply_route(c);
		break;
	case 2:
		changed = (!v) != c->tx_mute;
		c->tx_mute = !v;
		rc = apply_route(c);
		break;
	case 3:
		if (v < 0 || v > 8192) { rc = -EINVAL; break; }
		changed = v != c->pb.volume;
		c->pb.volume = v;
		if (c->pb.running)
			rc = msm7k_audpp_set_volume_and_pan(5, v, 0);
		break;
	}
	mutex_unlock(&c->ctl_lock);
	return rc ? rc : changed;
}

static const struct snd_kcontrol_new msm7k_controls[] = {
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "Audio Route",
	  .info = route_info, .get = route_get, .put = route_put },
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "Voice Volume",
	  .info = int_info, .get = int_get, .put = int_put, .private_value = 0 },
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "Voice Playback Switch",
	  .info = int_info, .get = int_get, .put = int_put, .private_value = 1 },
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "Voice Capture Switch",
	  .info = int_info, .get = int_get, .put = int_put, .private_value = 2 },
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "PCM Playback Volume",
	  .info = int_info, .get = int_get, .put = int_put, .private_value = 3 },
};

/* ---------------- /proc/asound/MSM7K/msm7k ---------------- */
static void proc_read(struct snd_info_entry *e, struct snd_info_buffer *b)
{
	struct msm7k_card *c = e->private_data;
	char *t = kmalloc(2048, GFP_KERNEL);
	if (!t)
		return;
	msm7k_adsp_stats(t, 2048);
	snd_iprintf(b, "%s", t);
	msm7k_pcm_stats(c, t, 2048);
	snd_iprintf(b, "%s", t);
	snd_iprintf(b, "acoustic: loaded %d\n", msm7k_acoustic_loaded());
	snd_iprintf(b, "snd: errors %u route %s (%u) volume %u rx_mute %d tx_mute %d\n",
		    msm7k_snd_errors(), c->pd->endpoints[c->route].name,
		    c->pd->endpoints[c->route].id, c->route_volume, c->rx_mute, c->tx_mute);
	kfree(t);
}

/* ---------------- 12a selftest (debug, off unless written) ---------------- */
static int st_runs, st_ok;
static volatile int st_enabled;
static int selftest_audplay;	/* 1: also get/enable/disable/put AUDPLAY0TASK (stock MP3 order) */
module_param(selftest_audplay, int, 0644);

static void st_event(void *priv, unsigned id, u16 *msg)
{
	if (id == 7 /* AUDPP_MSG_CFG_MSG */)
		st_enabled = msg[0] == 0xffff;
}
static void st_play_event(void *d, unsigned id, size_t len, void (*getevent)(void *, size_t))
{
	u16 msg[8];
	if (id != ADSP_MESSAGE_ID)
		getevent(msg, sizeof(msg));
}
static struct msm7k_adsp_ops st_play_ops = { .event = st_play_event };

static int selftest_cycle(struct msm7k_card *c)
{
	struct msm7k_audmgr_config cfg = {
		.tx_rate = RPC_AUD_DEF_SAMPLE_RATE_NONE, .rx_rate = RPC_AUD_DEF_SAMPLE_RATE_48000,
		.def_method = RPC_AUD_DEF_METHOD_HOST_PCM, .codec = RPC_AUD_DEF_CODEC_PCM,
		.snd_method = RPC_SND_METHOD_MIDI,
	};
	struct msm7k_adsp_module *play = NULL;
	int rc, t;

	rc = msm7k_audmgr_enable(&c->pb.am, &cfg);
	if (rc)
		return rc;
	if (selftest_audplay) {
		rc = msm7k_adsp_get("AUDPLAY0TASK", &play, &st_play_ops, NULL);
		if (rc)
			play = NULL;
		else
			rc = msm7k_adsp_enable(play);
	}
	if (!rc) {
		st_enabled = 0;
		rc = msm7k_audpp_enable(-1, st_event, NULL);
		for (t = 0; !rc && !st_enabled && t < 200; t++)
			msleep(10);
		if (!rc && !st_enabled)
			rc = -ETIMEDOUT;
		msm7k_audpp_disable(-1, NULL);
	}
	if (play) {
		msm7k_adsp_disable(play);
		msm7k_adsp_put(play);
	}
	if (msm7k_audmgr_disable(&c->pb.am) && !rc)
		rc = -EIO;
	return rc;
}

static int selftest_set(const char *val, const struct kernel_param *kp)
{
	struct msm7k_card *c = the_card;
	unsigned long n;
	int i, rc;

	if (kstrtoul(val, 0, &n) || n > 100)
		return -EINVAL;
	if (!c || !c->pcm)
		return -ENODEV;
	if (c->open_count)
		return -EBUSY;
	for (i = 0; i < n; i++) {
		st_runs++;
		rc = selftest_cycle(c);
		pr_info("msm7k-audio: selftest cycle %d: %d\n", st_runs, rc);
		if (rc)
			break;
		st_ok++;
		msleep(100);
	}
	return 0;
}
static int selftest_get(char *buf, const struct kernel_param *kp)
{
	return sprintf(buf, "%d/%d", st_ok, st_runs);
}
static int acoustic_reload_set(const char *val, const struct kernel_param *kp)
{
	struct msm7k_card *c = the_card;
	int rc;
	if (!c || !c->pcm)
		return -ENODEV;
	if (c->open_count)
		return -EBUSY;
	rc = msm7k_acoustic_request(c->dev);
	if (!rc) {
		mutex_lock(&c->ctl_lock);
		rc = apply_route(c);
		mutex_unlock(&c->ctl_lock);
	}
	return rc;
}
static int acoustic_reload_get(char *buf, const struct kernel_param *kp)
{
	return sprintf(buf, "%d", msm7k_acoustic_loaded());
}
static const struct kernel_param_ops acoustic_reload_ops = { .set = acoustic_reload_set, .get = acoustic_reload_get };
module_param_cb(acoustic_reload, &acoustic_reload_ops, NULL, 0644);

static const struct kernel_param_ops selftest_ops = { .set = selftest_set, .get = selftest_get };
module_param_cb(selftest, &selftest_ops, NULL, 0644);

/* ---------------- bring-up ---------------- */
static void msm7k_init_fn(struct work_struct *w)
{
	struct msm7k_card *c = the_card;
	int i, rc;

	/* the ONCRPC router learns the modem's servers asynchronously after boot: retry */
	rc = msm7k_snd_init();
	if (rc) {
		if (++init_tries < 60) {
			schedule_delayed_work(&init_work, HZ);
			return;
		}
		pr_err("msm7k-audio: SND service never appeared (%d); giving up\n", rc);
		return;
	}
	pr_info("msm7k-audio: SND service up after %d s\n", init_tries);
	rc = msm7k_adsp_init(c->dev, c->pd);
	if (rc)
		goto fail;
	rc = snd_card_new(c->dev, SNDRV_DEFAULT_IDX1, "MSM7K", THIS_MODULE, 0, &c->card);
	if (rc)
		goto fail;
	strscpy(c->card->driver, "msm7k", sizeof(c->card->driver));
	strscpy(c->card->shortname, "MSM7K ADSP", sizeof(c->card->shortname));
	strscpy(c->card->longname, "MSM7x00A ADSP audio (AMSS SND/AUDMGR/AUDPP via ONCRPC)",
		sizeof(c->card->longname));
	rc = msm7k_pcm_new(c);
	if (rc)
		goto fail_card;
	for (i = 0; i < ARRAY_SIZE(msm7k_controls); i++) {
		rc = snd_ctl_add(c->card, snd_ctl_new1(&msm7k_controls[i], c));
		if (rc)
			goto fail_card;
	}
	snd_card_ro_proc_new(c->card, "msm7k", c, proc_read);
	rc = snd_card_register(c->card);
	if (rc)
		goto fail_card;
	mutex_lock(&c->ctl_lock);
	rc = apply_route(c);
	mutex_unlock(&c->ctl_lock);
	pr_info("msm7k-audio: card registered; route %s volume %u (%d)\n",
		c->pd->endpoints[c->route].name, c->route_volume, rc);
	/* the modem's codec/mic tuning (stock: libhtc_acoustic at mediaserver start); without it the
	 * handset mic delivers only DC. request_firmware() may wait for userspace (ueventd/mdev). */
	if (acoustic_boot && !msm7k_acoustic_request(c->dev)) {
		mutex_lock(&c->ctl_lock);
		apply_route(c);
		mutex_unlock(&c->ctl_lock);
	}
	return;
fail_card:
	snd_card_free(c->card);
	c->card = NULL;
	c->pcm = NULL;
fail:
	pr_err("msm7k-audio: bring-up failed %d\n", rc);
}

/* DT sound node -> board data (3.4: board-hero-audio.c platform data) */
static int msm7k_parse_dt(struct platform_device *pdev, struct msm7k_audio_platform_data *pd)
{
	struct device_node *np = pdev->dev.of_node;
	struct resource *r;
	int n, i, rc;
	u32 def = 0;

	r = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!r)
		return -EINVAL;
	pd->ad5_phys = r->start;
	pd->ad5_size = resource_size(r);
	pd->irq = platform_get_irq(pdev, 0);
	if (pd->irq < 0)
		return pd->irq;
	n = of_property_count_strings(np, "qcom,snd-endpoint-names");
	if (n <= 0 || n != of_property_count_u32_elems(np, "qcom,snd-endpoint-ids"))
		return -EINVAL;
	pd->endpoints = devm_kcalloc(&pdev->dev, n, sizeof(*pd->endpoints), GFP_KERNEL);
	if (!pd->endpoints)
		return -ENOMEM;
	for (i = 0; i < n; i++) {
		rc = of_property_read_string_index(np, "qcom,snd-endpoint-names", i, &pd->endpoints[i].name);
		if (!rc)
			rc = of_property_read_u32_index(np, "qcom,snd-endpoint-ids", i, &pd->endpoints[i].id);
		if (rc)
			return rc;
	}
	pd->num_endpoints = n;
	of_property_read_u32(np, "qcom,default-endpoint", &def);
	pd->default_endpoint = def < n ? def : 0;
	return 0;
}

static int msm7k_probe(struct platform_device *pdev)
{
	struct msm7k_card *c;
	struct msm7k_audio_platform_data *pd;
	int rc;

	if (!enable) {
		dev_info(&pdev->dev, "disabled (msm7k_audio.enable=0)\n");
		return -ENODEV;
	}
	pd = devm_kzalloc(&pdev->dev, sizeof(*pd), GFP_KERNEL);
	c = devm_kzalloc(&pdev->dev, sizeof(*c), GFP_KERNEL);
	if (!pd || !c)
		return -ENOMEM;
	rc = msm7k_parse_dt(pdev, pd);
	if (rc)
		return dev_err_probe(&pdev->dev, rc, "bad DT sound node\n");
	/* DSP buffers (playback slots, capture frames) are handed to the DSP by physical address */
	rc = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (rc)
		return rc;
	c->dev = &pdev->dev;
	c->pd = pd;
	mutex_init(&c->ctl_lock);
	c->route = pd->default_endpoint;
	c->route_volume = clamp(init_route_volume, 0, 5);
	the_card = c;
	platform_set_drvdata(pdev, c);
	dev_info(&pdev->dev, "AD5 %08lx+%lx irq %d, %u endpoints, default %s\n", pd->ad5_phys,
		 pd->ad5_size, pd->irq, pd->num_endpoints, pd->endpoints[pd->default_endpoint].name);
	/* the card is built from a work item: the ONCRPC router learns the modem's SND server only
	 * some seconds after boot (msm7k_init_fn retries for 60 s) */
	INIT_DELAYED_WORK(&init_work, msm7k_init_fn);
	schedule_delayed_work(&init_work, HZ);
	return 0;
}

static const struct of_device_id msm7k_of_match[] = {
	{ .compatible = "qcom,msm7x00a-adsp-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7k_of_match);

/* No remove: the RPC endpoints, the MTOA server and the reader threads live for the whole boot
 * (the vendor router has no clean unregister path); built in only. */
static struct platform_driver msm7k_driver = {
	.probe = msm7k_probe,
	.driver = {
		.name = "msm7k-audio",
		.of_match_table = msm7k_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(msm7k_driver);

MODULE_DESCRIPTION("MSM7x00A ADSP audio as an ALSA card");
MODULE_LICENSE("GPL");
