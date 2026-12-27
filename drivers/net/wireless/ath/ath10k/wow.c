// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2015-2017 Qualcomm Atheros, Inc.
 * Copyright (c) 2018, The Linux Foundation. All rights reserved.
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include "mac.h"

#include <linux/ip.h>
#include <linux/ipv6.h>
#include <net/addrconf.h>
#include <net/if_inet6.h>
#include <net/mac80211.h>
#include "hif.h"
#include "core.h"
#include "debug.h"
#include "wmi.h"
#include "wmi-ops.h"

static bool ath10k_wow_unicast;
module_param_named(wow_unicast, ath10k_wow_unicast, bool, 0644);
MODULE_PARM_DESC(wow_unicast,
		 "Wake up on the packets for a connected station and when the connection is lost, in addition to the configured triggers");

static const struct wiphy_wowlan_support ath10k_wowlan_support = {
	.flags = WIPHY_WOWLAN_DISCONNECT |
		 WIPHY_WOWLAN_MAGIC_PKT,
	.pattern_min_len = WOW_MIN_PATTERN_SIZE,
	.pattern_max_len = WOW_MAX_PATTERN_SIZE,
	.max_pkt_offset = WOW_MAX_PKT_OFFSET,
};

static int ath10k_wow_vif_cleanup(struct ath10k_vif *arvif)
{
	struct ath10k *ar = arvif->ar;
	int i, ret;

	for (i = 0; i < WOW_EVENT_MAX; i++) {
		ret = ath10k_wmi_wow_add_wakeup_event(ar, arvif->vdev_id, i, 0);
		if (ret) {
			ath10k_warn(ar, "failed to issue wow wakeup for event %s on vdev %i: %d\n",
				    wow_wakeup_event(i), arvif->vdev_id, ret);
			return ret;
		}
	}

	for (i = 0; i < ar->wow.max_num_patterns; i++) {
		ret = ath10k_wmi_wow_del_pattern(ar, arvif->vdev_id, i);
		if (ret) {
			ath10k_warn(ar, "failed to delete wow pattern %d for vdev %i: %d\n",
				    i, arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

static int ath10k_wow_cleanup(struct ath10k *ar)
{
	struct ath10k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		ret = ath10k_wow_vif_cleanup(arvif);
		if (ret) {
			ath10k_warn(ar, "failed to clean wow wakeups on vdev %i: %d\n",
				    arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

/*
 * Convert a 802.3 format to a 802.11 format.
 *         +------------+-----------+--------+----------------+
 * 802.3:  |dest mac(6B)|src mac(6B)|type(2B)|     body...    |
 *         +------------+-----------+--------+----------------+
 *                |__         |_______    |____________  |________
 *                   |                |                |          |
 *         +--+------------+----+-----------+---------------+-----------+
 * 802.11: |4B|dest mac(6B)| 6B |src mac(6B)|  8B  |type(2B)|  body...  |
 *         +--+------------+----+-----------+---------------+-----------+
 */
static void ath10k_wow_convert_8023_to_80211(struct cfg80211_pkt_pattern *new,
					     const struct cfg80211_pkt_pattern *old)
{
	u8 hdr_8023_pattern[ETH_HLEN] = {};
	u8 hdr_8023_bit_mask[ETH_HLEN] = {};
	u8 hdr_80211_pattern[WOW_HDR_LEN] = {};
	u8 hdr_80211_bit_mask[WOW_HDR_LEN] = {};

	int total_len = old->pkt_offset + old->pattern_len;
	int hdr_80211_end_offset;

	struct ieee80211_hdr_3addr *new_hdr_pattern =
		(struct ieee80211_hdr_3addr *)hdr_80211_pattern;
	struct ieee80211_hdr_3addr *new_hdr_mask =
		(struct ieee80211_hdr_3addr *)hdr_80211_bit_mask;
	struct ethhdr *old_hdr_pattern = (struct ethhdr *)hdr_8023_pattern;
	struct ethhdr *old_hdr_mask = (struct ethhdr *)hdr_8023_bit_mask;
	int hdr_len = sizeof(*new_hdr_pattern);

	struct rfc1042_hdr *new_rfc_pattern =
		(struct rfc1042_hdr *)(hdr_80211_pattern + hdr_len);
	struct rfc1042_hdr *new_rfc_mask =
		(struct rfc1042_hdr *)(hdr_80211_bit_mask + hdr_len);
	int rfc_len = sizeof(*new_rfc_pattern);

	memcpy(hdr_8023_pattern + old->pkt_offset,
	       old->pattern, ETH_HLEN - old->pkt_offset);
	memcpy(hdr_8023_bit_mask + old->pkt_offset,
	       old->mask, ETH_HLEN - old->pkt_offset);

	/* Copy destination address */
	memcpy(new_hdr_pattern->addr1, old_hdr_pattern->h_dest, ETH_ALEN);
	memcpy(new_hdr_mask->addr1, old_hdr_mask->h_dest, ETH_ALEN);

	/* Copy source address */
	memcpy(new_hdr_pattern->addr3, old_hdr_pattern->h_source, ETH_ALEN);
	memcpy(new_hdr_mask->addr3, old_hdr_mask->h_source, ETH_ALEN);

	/* Copy logic link type */
	memcpy(&new_rfc_pattern->snap_type,
	       &old_hdr_pattern->h_proto,
	       sizeof(old_hdr_pattern->h_proto));
	memcpy(&new_rfc_mask->snap_type,
	       &old_hdr_mask->h_proto,
	       sizeof(old_hdr_mask->h_proto));

	/* Calculate new pkt_offset */
	if (old->pkt_offset < ETH_ALEN)
		new->pkt_offset = old->pkt_offset +
			offsetof(struct ieee80211_hdr_3addr, addr1);
	else if (old->pkt_offset < offsetof(struct ethhdr, h_proto))
		new->pkt_offset = old->pkt_offset +
			offsetof(struct ieee80211_hdr_3addr, addr3) -
			offsetof(struct ethhdr, h_source);
	else
		new->pkt_offset = old->pkt_offset + hdr_len + rfc_len - ETH_HLEN;

	/* Calculate new hdr end offset */
	if (total_len > ETH_HLEN)
		hdr_80211_end_offset = hdr_len + rfc_len;
	else if (total_len > offsetof(struct ethhdr, h_proto))
		hdr_80211_end_offset = hdr_len + rfc_len + total_len - ETH_HLEN;
	else if (total_len > ETH_ALEN)
		hdr_80211_end_offset = total_len - ETH_ALEN +
			offsetof(struct ieee80211_hdr_3addr, addr3);
	else
		hdr_80211_end_offset = total_len +
			offsetof(struct ieee80211_hdr_3addr, addr1);

	new->pattern_len = hdr_80211_end_offset - new->pkt_offset;

	memcpy((u8 *)new->pattern,
	       hdr_80211_pattern + new->pkt_offset,
	       new->pattern_len);
	memcpy((u8 *)new->mask,
	       hdr_80211_bit_mask + new->pkt_offset,
	       new->pattern_len);

	if (total_len > ETH_HLEN) {
		/* Copy frame body */
		memcpy((u8 *)new->pattern + new->pattern_len,
		       (void *)old->pattern + ETH_HLEN - old->pkt_offset,
		       total_len - ETH_HLEN);
		memcpy((u8 *)new->mask + new->pattern_len,
		       (void *)old->mask + ETH_HLEN - old->pkt_offset,
		       total_len - ETH_HLEN);

		new->pattern_len += total_len - ETH_HLEN;
	}
}

static int ath10k_wmi_pno_check(struct ath10k *ar, u32 vdev_id,
				struct cfg80211_sched_scan_request *nd_config,
				struct wmi_pno_scan_req *pno)
{
	int i, j, n, band, ret = 0;
	u8 ssid_len;

	pno->enable = 1;
	pno->vdev_id = vdev_id;
	pno->uc_networks_count = nd_config->n_match_sets;

	if (!pno->uc_networks_count ||
	    pno->uc_networks_count > WMI_PNO_MAX_SUPP_NETWORKS)
		return -EINVAL;

	if (nd_config->n_channels > WMI_PNO_MAX_NETW_CHANNELS_EX)
		return -EINVAL;

	/* Filling per profile  params */
	for (i = 0; i < pno->uc_networks_count; i++) {
		ssid_len = nd_config->match_sets[i].ssid.ssid_len;

		if (ssid_len == 0 || ssid_len > 32)
			return -EINVAL;

		pno->a_networks[i].ssid.ssid_len = __cpu_to_le32(ssid_len);

		memcpy(pno->a_networks[i].ssid.ssid,
		       nd_config->match_sets[i].ssid.ssid,
		       nd_config->match_sets[i].ssid.ssid_len);
		pno->a_networks[i].authentication = 0;
		pno->a_networks[i].encryption     = 0;
		pno->a_networks[i].bcast_nw_type  = 0;

		/*Copying list of valid channel into request */
		pno->a_networks[i].channel_count = nd_config->n_channels;
		pno->a_networks[i].rssi_threshold = nd_config->match_sets[i].rssi_thold;

		/*
		 * The target looks on the channels in this order and stops at
		 * the first network: the one on 5 GHz is better.
		 */
		n = 0;
		for (band = NUM_NL80211_BANDS - 1; band >= 0; band--) {
			for (j = 0; j < nd_config->n_channels; j++) {
				if (nd_config->channels[j]->band != band)
					continue;

				pno->a_networks[i].channels[n++] =
					nd_config->channels[j]->center_freq;
			}
		}
	}

	/* set scan to passive if no SSIDs are specified in the request */
	if (nd_config->n_ssids == 0)
		pno->do_passive_scan = true;
	else
		pno->do_passive_scan = false;

	for (i = 0; i < nd_config->n_ssids; i++) {
		j = 0;
		while (j < pno->uc_networks_count) {
			if (__le32_to_cpu(pno->a_networks[j].ssid.ssid_len) ==
				nd_config->ssids[i].ssid_len &&
			(memcmp(pno->a_networks[j].ssid.ssid,
				nd_config->ssids[i].ssid,
				__le32_to_cpu(pno->a_networks[j].ssid.ssid_len)) == 0)) {
				pno->a_networks[j].bcast_nw_type = BCAST_HIDDEN;
				break;
			}
			j++;
		}
	}

	if (nd_config->n_scan_plans == 2) {
		pno->fast_scan_period = nd_config->scan_plans[0].interval * MSEC_PER_SEC;
		pno->fast_scan_max_cycles = nd_config->scan_plans[0].iterations;
		pno->slow_scan_period =
			nd_config->scan_plans[1].interval * MSEC_PER_SEC;
	} else if (nd_config->n_scan_plans == 1) {
		pno->fast_scan_period = nd_config->scan_plans[0].interval * MSEC_PER_SEC;
		pno->fast_scan_max_cycles = 1;
		pno->slow_scan_period = nd_config->scan_plans[0].interval * MSEC_PER_SEC;
	} else {
		ath10k_warn(ar, "Invalid number of scan plans %d !!",
			    nd_config->n_scan_plans);
	}

	if (nd_config->flags & NL80211_SCAN_FLAG_RANDOM_ADDR) {
		/* enable mac randomization */
		pno->enable_pno_scan_randomization = 1;
		memcpy(pno->mac_addr, nd_config->mac_addr, ETH_ALEN);
		memcpy(pno->mac_addr_mask, nd_config->mac_addr_mask, ETH_ALEN);
	}

	pno->delay_start_time = nd_config->delay * MSEC_PER_SEC;

	/* Current FW does not support min-max range for dwell time */
	pno->active_max_time = WMI_ACTIVE_MAX_CHANNEL_TIME;
	pno->passive_max_time = WMI_PASSIVE_MAX_CHANNEL_TIME;
	return ret;
}

static int ath10k_vif_wow_add_pattern(struct ath10k_vif *arvif,
				      const struct cfg80211_pkt_pattern *pattern,
				      int pattern_id)
{
	u8 bitmask[WOW_MAX_PATTERN_SIZE] = {};
	u8 ath_pattern[WOW_MAX_PATTERN_SIZE] = {};
	u8 ath_bitmask[WOW_MAX_PATTERN_SIZE] = {};
	struct cfg80211_pkt_pattern new_pattern = {};
	struct cfg80211_pkt_pattern old_pattern = *pattern;
	struct ath10k *ar = arvif->ar;
	int j, ret;

	new_pattern.pattern = ath_pattern;
	new_pattern.mask = ath_bitmask;

	/* convert bytemask to bitmask */
	for (j = 0; j < pattern->pattern_len; j++)
		if (pattern->mask[j / 8] & BIT(j % 8))
			bitmask[j] = 0xff;
	old_pattern.mask = bitmask;

	if (ar->wmi.rx_decap_mode == ATH10K_HW_TXRX_NATIVE_WIFI) {
		if (pattern->pkt_offset < ETH_HLEN) {
			ath10k_wow_convert_8023_to_80211(&new_pattern,
							 &old_pattern);
		} else {
			new_pattern = old_pattern;
			new_pattern.pkt_offset += WOW_HDR_LEN - ETH_HLEN;
		}
	}

	if (WARN_ON(new_pattern.pattern_len > WOW_MAX_PATTERN_SIZE))
		return -EINVAL;

	ret = ath10k_wmi_wow_add_pattern(ar, arvif->vdev_id,
					 pattern_id,
					 new_pattern.pattern,
					 new_pattern.mask,
					 new_pattern.pattern_len,
					 new_pattern.pkt_offset);
	if (ret)
		ath10k_warn(ar, "failed to add pattern %i to vdev %i: %d\n",
			    pattern_id, arvif->vdev_id, ret);

	return ret;
}

/* A pattern for the frames to the station of type @proto (any type if it is 0)
 * that have, @offset bytes after the Ethernet header, @len bytes equal to @data
 */
static int ath10k_vif_wow_add_frame(struct ath10k_vif *arvif, int pattern_id,
				    __be16 proto, int offset, const void *data,
				    int len)
{
	u8 frame[ETH_HLEN + sizeof(struct ipv6hdr)] = {};
	u8 mask[DIV_ROUND_UP(sizeof(frame), BITS_PER_BYTE)] = {};
	struct cfg80211_pkt_pattern pattern = {
		.pattern = frame,
		.mask = mask,
		.pattern_len = ETH_ALEN,
	};
	int i;

	memcpy(frame, arvif->vif->addr, ETH_ALEN);
	for (i = 0; i < ETH_ALEN; i++)
		mask[i / BITS_PER_BYTE] |= BIT(i % BITS_PER_BYTE);

	if (proto) {
		memcpy(frame + 2 * ETH_ALEN, &proto, sizeof(proto));
		for (i = 2 * ETH_ALEN; i < ETH_HLEN; i++)
			mask[i / BITS_PER_BYTE] |= BIT(i % BITS_PER_BYTE);
		pattern.pattern_len = ETH_HLEN;
	}

	if (len) {
		offset += ETH_HLEN;
		memcpy(frame + offset, data, len);
		for (i = offset; i < offset + len; i++)
			mask[i / BITS_PER_BYTE] |= BIT(i % BITS_PER_BYTE);
		pattern.pattern_len = offset + len;
	}

	return ath10k_vif_wow_add_pattern(arvif, &pattern, pattern_id);
}

/* The different /64 networks of the station. An address used by a translator
 * (464XLAT) is an anycast one. Returns how many they are, @max + 1 if they are
 * more than @max
 */
static int ath10k_wow_get_ipv6_prefixes(struct ath10k_vif *arvif,
					__be64 *prefixes, int max, bool *global)
{
	struct wireless_dev *wdev = ieee80211_vif_to_wdev(arvif->vif);
	struct inet6_ifaddr *ifa;
	struct ifacaddr6 *aca;
	struct inet6_dev *idev;
	__be64 prefix;
	int n = 0, i;

	if (!IS_ENABLED(CONFIG_IPV6) || !wdev || !wdev->netdev)
		return 0;

	rcu_read_lock();
	idev = __in6_dev_get(wdev->netdev);
	if (!idev)
		goto out;

	read_lock_bh(&idev->lock);
	list_for_each_entry(ifa, &idev->addr_list, if_list) {
		if (ifa->flags & IFA_F_DADFAILED)
			continue;
		if (!(ipv6_addr_type(&ifa->addr) & IPV6_ADDR_LINKLOCAL))
			*global = true;
		memcpy(&prefix, &ifa->addr, sizeof(prefix));
		for (i = 0; i < n && prefixes[i] != prefix; i++)
			;
		if (i < n)
			continue;
		if (n == max) {
			n++;
			break;
		}
		prefixes[n++] = prefix;
	}
	read_unlock_bh(&idev->lock);

	for (aca = rcu_dereference(idev->ac_list); aca && n <= max;
	     aca = rcu_dereference(aca->aca_next)) {
		memcpy(&prefix, &aca->aca_addr, sizeof(prefix));
		for (i = 0; i < n && prefixes[i] != prefix; i++)
			;
		if (i < n)
			continue;
		if (n < max)
			prefixes[n] = prefix;
		n++;
	}
out:
	rcu_read_unlock();
	return n;
}

/* Wake up on what is sent to this station. The destination of the frame does
 * not say it: many access points deliver broadcast and multicast packets to
 * every station as unicast frames, and the announcements of a TV would wake the
 * host every few seconds. Look at the destination of the packet too. The frames
 * of the key handshakes have none.
 */
static int ath10k_vif_wow_add_unicast(struct ath10k_vif *arvif, int pattern_id)
{
	const struct ieee80211_vif_cfg *cfg = &arvif->vif->cfg;
	struct ath10k *ar = arvif->ar;
	__be64 prefixes[8];
	bool global = false;
	int ret, i, n;

	n = ath10k_wow_get_ipv6_prefixes(arvif, prefixes, ARRAY_SIZE(prefixes),
					 &global);

	/* No address yet, or too many of them: any frame */
	if ((!cfg->arp_addr_cnt && !global) || n > ARRAY_SIZE(prefixes) ||
	    cfg->arp_addr_cnt > IEEE80211_BSS_ARP_ADDR_LIST_LEN ||
	    pattern_id + 1 + cfg->arp_addr_cnt + n > ar->wow.max_num_patterns)
		return ath10k_vif_wow_add_frame(arvif, pattern_id, 0, 0, NULL, 0);

	ret = ath10k_vif_wow_add_frame(arvif, pattern_id++, htons(ETH_P_PAE),
				       0, NULL, 0);

	for (i = 0; !ret && i < cfg->arp_addr_cnt; i++)
		ret = ath10k_vif_wow_add_frame(arvif, pattern_id++,
					       htons(ETH_P_IP),
					       offsetof(struct iphdr, daddr),
					       &cfg->arp_addr_list[i],
					       sizeof(cfg->arp_addr_list[i]));

	for (i = 0; !ret && i < n; i++)
		ret = ath10k_vif_wow_add_frame(arvif, pattern_id++,
					       htons(ETH_P_IPV6),
					       offsetof(struct ipv6hdr, daddr),
					       &prefixes[i], sizeof(prefixes[i]));

	return ret;
}

static int ath10k_vif_wow_set_wakeups(struct ath10k_vif *arvif,
				      struct cfg80211_wowlan *wowlan)
{
	int ret, i;
	unsigned long wow_mask = 0;
	struct ath10k *ar = arvif->ar;
	const struct cfg80211_pkt_pattern *patterns = wowlan->patterns;
	int pattern_id = 0;

	/* Setup requested WOW features */
	switch (arvif->vdev_type) {
	case WMI_VDEV_TYPE_IBSS:
		__set_bit(WOW_BEACON_EVENT, &wow_mask);
		fallthrough;
	case WMI_VDEV_TYPE_AP:
		__set_bit(WOW_DEAUTH_RECVD_EVENT, &wow_mask);
		__set_bit(WOW_DISASSOC_RECVD_EVENT, &wow_mask);
		__set_bit(WOW_PROBE_REQ_WPS_IE_EVENT, &wow_mask);
		__set_bit(WOW_AUTH_REQ_EVENT, &wow_mask);
		__set_bit(WOW_ASSOC_REQ_EVENT, &wow_mask);
		__set_bit(WOW_HTT_EVENT, &wow_mask);
		__set_bit(WOW_RA_MATCH_EVENT, &wow_mask);
		break;
	case WMI_VDEV_TYPE_STA:
		if (wowlan->disconnect || ath10k_wow_unicast) {
			__set_bit(WOW_DEAUTH_RECVD_EVENT, &wow_mask);
			__set_bit(WOW_DISASSOC_RECVD_EVENT, &wow_mask);
			__set_bit(WOW_BMISS_EVENT, &wow_mask);
			__set_bit(WOW_CSA_IE_EVENT, &wow_mask);
		}

		if (wowlan->magic_pkt)
			__set_bit(WOW_MAGIC_PKT_RECVD_EVENT, &wow_mask);

		if (wowlan->nd_config) {
			struct wmi_pno_scan_req *pno;
			int ret;

			pno = kzalloc_obj(*pno);
			if (!pno)
				return -ENOMEM;

			ar->nlo_enabled = true;

			ret = ath10k_wmi_pno_check(ar, arvif->vdev_id,
						   wowlan->nd_config, pno);
			if (!ret) {
				ath10k_wmi_wow_config_pno(ar, arvif->vdev_id, pno);
				__set_bit(WOW_NLO_DETECTED_EVENT, &wow_mask);
			}

			kfree(pno);
		}

		if (ar->sched_scan.arvif == arvif)
			__set_bit(WOW_NLO_DETECTED_EVENT, &wow_mask);
		break;
	default:
		break;
	}

	for (i = 0; i < wowlan->n_patterns; i++) {
		if (patterns[i].pattern_len > WOW_MAX_PATTERN_SIZE)
			continue;

		ret = ath10k_vif_wow_add_pattern(arvif, &patterns[i], pattern_id);
		if (ret)
			return ret;

		pattern_id++;
		__set_bit(WOW_PATTERN_MATCH_EVENT, &wow_mask);
	}

	if (ath10k_wow_unicast && arvif->vdev_type == WMI_VDEV_TYPE_STA &&
	    arvif->is_up && pattern_id < ar->wow.max_num_patterns) {
		ret = ath10k_vif_wow_add_unicast(arvif, pattern_id);
		if (ret)
			return ret;

		__set_bit(WOW_PATTERN_MATCH_EVENT, &wow_mask);
	}

	for (i = 0; i < WOW_EVENT_MAX; i++) {
		if (!test_bit(i, &wow_mask))
			continue;
		ret = ath10k_wmi_wow_add_wakeup_event(ar, arvif->vdev_id, i, 1);
		if (ret) {
			ath10k_warn(ar, "failed to enable wakeup event %s on vdev %i: %d\n",
				    wow_wakeup_event(i), arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

static int ath10k_wow_set_wakeups(struct ath10k *ar,
				  struct cfg80211_wowlan *wowlan)
{
	struct ath10k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		ret = ath10k_vif_wow_set_wakeups(arvif, wowlan);
		if (ret) {
			ath10k_warn(ar, "failed to set wow wakeups on vdev %i: %d\n",
				    arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

static int ath10k_vif_wow_clean_nlo(struct ath10k_vif *arvif)
{
	int ret = 0;
	struct ath10k *ar = arvif->ar;

	switch (arvif->vdev_type) {
	case WMI_VDEV_TYPE_STA:
		if (ar->nlo_enabled) {
			struct wmi_pno_scan_req *pno;

			pno = kzalloc_obj(*pno);
			if (!pno)
				return -ENOMEM;

			pno->enable = 0;
			ar->nlo_enabled = false;
			ret = ath10k_wmi_wow_config_pno(ar, arvif->vdev_id, pno);
			kfree(pno);
		}
		break;
	default:
		break;
	}
	return ret;
}

static int ath10k_wow_nlo_cleanup(struct ath10k *ar)
{
	struct ath10k_vif *arvif;
	int ret = 0;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		ret = ath10k_vif_wow_clean_nlo(arvif);
		if (ret) {
			ath10k_warn(ar, "failed to clean nlo settings on vdev %i: %d\n",
				    arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

/* Addresses of the station, the global ones first */
static int ath10k_wow_get_ipv6_addrs(struct ath10k_vif *arvif,
				     struct in6_addr *addrs, int max)
{
	struct wireless_dev *wdev = ieee80211_vif_to_wdev(arvif->vif);
	struct inet6_ifaddr *ifa;
	struct inet6_dev *idev;
	int n = 0, pass;

	if (!IS_ENABLED(CONFIG_IPV6) || !wdev || !wdev->netdev)
		return 0;

	rcu_read_lock();
	idev = __in6_dev_get(wdev->netdev);
	if (!idev)
		goto out;

	read_lock_bh(&idev->lock);
	for (pass = 0; pass < 2; pass++) {
		list_for_each_entry(ifa, &idev->addr_list, if_list) {
			bool ll = ipv6_addr_type(&ifa->addr) & IPV6_ADDR_LINKLOCAL;

			if (n == max)
				break;
			if (ll != (pass == 1) || ifa->flags & IFA_F_DADFAILED)
				continue;
			addrs[n++] = ifa->addr;
		}
	}
	read_unlock_bh(&idev->lock);
out:
	rcu_read_unlock();
	return n;
}

/* Let the target answer to ARP requests and to neighbour solicitations while
 * the host sleeps. This is an optimization: carry on without it on errors.
 */
static void ath10k_wow_arp_ns_offload(struct ath10k *ar, bool enable)
{
	struct in6_addr ipv6_addr[WMI_MAX_NS_OFFLOADS];
	struct wmi_arp_ns_offload_arg arg;
	struct ath10k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		if (arvif->vdev_type != WMI_VDEV_TYPE_STA || !arvif->is_up)
			continue;

		memset(&arg, 0, sizeof(arg));
		if (enable) {
			arg.mac_addr = arvif->vif->addr;
			arg.ipv4_addr = arvif->vif->cfg.arp_addr_list;
			arg.ipv4_count = min(arvif->vif->cfg.arp_addr_cnt,
					     IEEE80211_BSS_ARP_ADDR_LIST_LEN);
			arg.ipv6_addr = ipv6_addr;
			arg.ipv6_count = ath10k_wow_get_ipv6_addrs(arvif, ipv6_addr,
								   ARRAY_SIZE(ipv6_addr));
		}

		ret = ath10k_wmi_set_arp_ns_offload(ar, arvif->vdev_id, &arg);
		if (ret && ret != -EOPNOTSUPP)
			ath10k_warn(ar, "failed to set arp ns offload on vdev %i: %d\n",
				    arvif->vdev_id, ret);
	}
}

static int ath10k_wow_enable(struct ath10k *ar)
{
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	reinit_completion(&ar->target_suspend);
	ar->target_suspend_nack = false;

	ret = ath10k_wmi_wow_enable(ar);
	if (ret) {
		ath10k_warn(ar, "failed to issue wow enable: %d\n", ret);
		return ret;
	}

	ret = wait_for_completion_timeout(&ar->target_suspend, 3 * HZ);
	if (ret == 0) {
		ath10k_warn(ar, "timed out while waiting for suspend completion\n");
		return -ETIMEDOUT;
	}

	if (ar->target_suspend_nack) {
		ath10k_warn(ar, "target refused to enter wow\n");
		return -EBUSY;
	}

	return 0;
}

static int ath10k_wow_wakeup(struct ath10k *ar)
{
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	reinit_completion(&ar->wow.wakeup_completed);

	ret = ath10k_wmi_wow_host_wakeup_ind(ar);
	if (ret) {
		ath10k_warn(ar, "failed to send wow wakeup indication: %d\n",
			    ret);
		return ret;
	}

	ret = wait_for_completion_timeout(&ar->wow.wakeup_completed, 3 * HZ);
	if (ret == 0) {
		ath10k_warn(ar, "timed out while waiting for wow wakeup completion\n");
		return -ETIMEDOUT;
	}

	return 0;
}

int ath10k_wow_op_suspend(struct ieee80211_hw *hw,
			  struct cfg80211_wowlan *wowlan)
{
	struct ath10k *ar = hw->priv;
	int ret;

	mutex_lock(&ar->conf_mutex);

	if (WARN_ON(!test_bit(ATH10K_FW_FEATURE_WOWLAN_SUPPORT,
			      ar->running_fw->fw_file.fw_features))) {
		ret = 1;
		goto exit;
	}

	ret =  ath10k_wow_cleanup(ar);
	if (ret) {
		ath10k_warn(ar, "failed to clear wow wakeup events: %d\n",
			    ret);
		goto exit;
	}

	ret = ath10k_wow_set_wakeups(ar, wowlan);
	if (ret) {
		ath10k_warn(ar, "failed to set wow wakeup events: %d\n",
			    ret);
		goto cleanup;
	}

	ath10k_wow_arp_ns_offload(ar, true);

	ath10k_mac_wait_tx_complete(ar);

	ret = ath10k_wow_enable(ar);
	if (ret) {
		ath10k_warn(ar, "failed to start wow: %d\n", ret);
		goto cleanup;
	}

	ret = ath10k_hif_suspend(ar);
	if (ret) {
		ath10k_warn(ar, "failed to suspend hif: %d\n", ret);
		goto wakeup;
	}

	goto exit;

wakeup:
	ath10k_wow_wakeup(ar);

cleanup:
	ath10k_wow_arp_ns_offload(ar, false);
	ath10k_wow_cleanup(ar);

exit:
	/* Without WoW the stack leaves the network before it sleeps */
	if (ret) {
		if (ar->state != ATH10K_STATE_WEDGED)
			ath10k_core_stay_awake(ar);
		ar->wow.failed = true;
	}

	mutex_unlock(&ar->conf_mutex);
	return ret ? 1 : 0;
}

void ath10k_wow_op_set_wakeup(struct ieee80211_hw *hw, bool enabled)
{
	struct ath10k *ar = hw->priv;

	mutex_lock(&ar->conf_mutex);
	if (test_bit(ATH10K_FW_FEATURE_WOWLAN_SUPPORT,
		     ar->running_fw->fw_file.fw_features)) {
		device_set_wakeup_enable(ar->dev, enabled);
	}
	mutex_unlock(&ar->conf_mutex);
}

int ath10k_wow_op_resume(struct ieee80211_hw *hw)
{
	struct ath10k *ar = hw->priv;
	int ret;

	mutex_lock(&ar->conf_mutex);

	if (WARN_ON(!test_bit(ATH10K_FW_FEATURE_WOWLAN_SUPPORT,
			      ar->running_fw->fw_file.fw_features))) {
		ret = 1;
		goto exit;
	}

	ret = ath10k_hif_resume(ar);
	if (ret) {
		ath10k_warn(ar, "failed to resume hif: %d\n", ret);
		goto exit;
	}

	ret = ath10k_wow_wakeup(ar);
	if (ret)
		ath10k_warn(ar, "failed to wakeup from wow: %d\n", ret);
	else
		ar->wow.failed = false;

	ath10k_wow_arp_ns_offload(ar, false);

	ret = ath10k_wow_nlo_cleanup(ar);
	if (ret)
		ath10k_warn(ar, "failed to cleanup nlo: %d\n", ret);

exit:
	if (ret) {
		switch (ar->state) {
		case ATH10K_STATE_ON:
			ar->state = ATH10K_STATE_RESTARTING;
			ret = 1;
			break;
		case ATH10K_STATE_OFF:
		case ATH10K_STATE_RESTARTING:
		case ATH10K_STATE_RESTARTED:
		case ATH10K_STATE_UTF:
		case ATH10K_STATE_WEDGED:
			ath10k_warn(ar, "encountered unexpected device state %d on resume, cannot recover\n",
				    ar->state);
			ret = -EIO;
			break;
		}
	}

	mutex_unlock(&ar->conf_mutex);
	return ret;
}

/*
 * The network list offload: the target looks for the networks by itself, also
 * in WoW, and tells the host only when it finds one.
 */
int ath10k_wow_op_sched_scan_start(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif,
				   struct cfg80211_sched_scan_request *req,
				   struct ieee80211_scan_ies *ies)
{
	struct ath10k *ar = hw->priv;
	struct ath10k_vif *arvif = (void *)vif->drv_priv;
	struct wmi_pno_scan_req *pno;
	int ret;

	pno = kzalloc_obj(*pno);
	if (!pno)
		return -ENOMEM;

	mutex_lock(&ar->conf_mutex);

	ret = ath10k_wmi_pno_check(ar, arvif->vdev_id, req, pno);
	if (ret)
		goto err;

	ret = ath10k_wmi_wow_config_pno(ar, arvif->vdev_id, pno);
	if (ret) {
		ath10k_warn(ar, "failed to start the scheduled scan on vdev %i: %d\n",
			    arvif->vdev_id, ret);
		goto err;
	}

	kfree(ar->sched_scan.req);
	ar->sched_scan.req = pno;
	ar->sched_scan.arvif = arvif;

	mutex_unlock(&ar->conf_mutex);
	return 0;

err:
	mutex_unlock(&ar->conf_mutex);
	kfree(pno);
	return ret;
}

int ath10k_wow_op_sched_scan_stop(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif)
{
	struct ath10k *ar = hw->priv;
	struct ath10k_vif *arvif = (void *)vif->drv_priv;
	int ret = 0;

	mutex_lock(&ar->conf_mutex);

	if (ar->sched_scan.arvif != arvif)
		goto exit;

	ar->sched_scan.req->enable = 0;
	ret = ath10k_wmi_wow_config_pno(ar, arvif->vdev_id, ar->sched_scan.req);
	if (ret)
		ath10k_warn(ar, "failed to stop the scheduled scan on vdev %i: %d\n",
			    arvif->vdev_id, ret);

	kfree(ar->sched_scan.req);
	ar->sched_scan.req = NULL;
	ar->sched_scan.arvif = NULL;

exit:
	mutex_unlock(&ar->conf_mutex);

	cancel_delayed_work_sync(&ar->sched_scan.found_work);
	return ret;
}

int ath10k_wow_init(struct ath10k *ar)
{
	if (!test_bit(ATH10K_FW_FEATURE_WOWLAN_SUPPORT,
		      ar->running_fw->fw_file.fw_features))
		return 0;

	if (WARN_ON(!test_bit(WMI_SERVICE_WOW, ar->wmi.svc_map)))
		return -EINVAL;

	ar->wow.wowlan_support = ath10k_wowlan_support;

	if (ar->wmi.rx_decap_mode == ATH10K_HW_TXRX_NATIVE_WIFI) {
		ar->wow.wowlan_support.pattern_max_len -= WOW_MAX_REDUCE;
		ar->wow.wowlan_support.max_pkt_offset -= WOW_MAX_REDUCE;
	}

	if (test_bit(WMI_SERVICE_NLO, ar->wmi.svc_map)) {
		ar->wow.wowlan_support.flags |= WIPHY_WOWLAN_NET_DETECT;
		ar->wow.wowlan_support.max_nd_match_sets = WMI_PNO_MAX_SUPP_NETWORKS;
	}

	ar->wow.wowlan_support.n_patterns = ar->wow.max_num_patterns;
	ar->hw->wiphy->wowlan = &ar->wow.wowlan_support;

	device_set_wakeup_capable(ar->dev, true);

	return 0;
}
