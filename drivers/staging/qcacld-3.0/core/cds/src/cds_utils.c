/*
 * Copyright (c) 2014-2019 The Linux Foundation. All rights reserved.
 *
 * Permission to use, copy, modify, and/or distribute this software for
 * any purpose with or without fee is hereby granted, provided that the
 * above copyright notice and this permission notice appear in all
 * copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL
 * WARRANTIES WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE
 * AUTHOR BE LIABLE FOR ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL
 * DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR
 * PROFITS, WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE OR OTHER
 * TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR
 * PERFORMANCE OF THIS SOFTWARE.
 */

/*============================================================================
   FILE:         cds_utils.c

   OVERVIEW:     This source file contains definitions for CDS crypto APIs
   The four APIs mentioned in this file are used for
   initializing, and de-initializing a crypto context, and
   obtaining truly random data (for keys), as well as
   SHA1 HMAC, and AES encrypt and decrypt routines.

   The routines include:
   cds_crypto_init() - Initializes Crypto module
   cds_crypto_deinit() - De-initializes Crypto module
   cds_rand_get_bytes() - Generates random byte

   DEPENDENCIES:
   ============================================================================*/

/*----------------------------------------------------------------------------
 * Include Files
 * -------------------------------------------------------------------------*/

#include "qdf_trace.h"
#include "cds_utils.h"
#include "qdf_mem.h"

#include <linux/err.h>
#include <linux/random.h>
#include <linux/scatterlist.h>
#include <linux/completion.h>
#include <linux/ieee80211.h>
#include <crypto/hash.h>
#include <crypto/aes-cbc-macs.h>

#include "cds_ieee80211_common.h"
#include <qdf_crypto.h>

/*----------------------------------------------------------------------------
 * Preprocessor Definitions and Constants
 * -------------------------------------------------------------------------*/
#define AAD_LEN 20
#define CMAC_IPN_LEN 6
#define CMAC_TLEN 8             /* CMAC TLen = 64 bits (8 octets) */
#define GMAC_NONCE_LEN 12

/*----------------------------------------------------------------------------
 * Type Declarations
 * -------------------------------------------------------------------------*/
/*----------------------------------------------------------------------------
 * Global Data Definitions
 * -------------------------------------------------------------------------*/
/*----------------------------------------------------------------------------
 * Static Variable Definitions
 * -------------------------------------------------------------------------*/

/*----------------------------------------------------------------------------
   Function Definitions and Documentation
 * -------------------------------------------------------------------------*/
#ifdef WLAN_FEATURE_11W
static void cds_cmac_calc_mic(const u8 *igtk,
			      const struct ieee80211_frame *hdr,
			      const u8 *end, u8 *mic)
{
	static const u8 zero_mic[CMAC_TLEN];
	const u8 *body = (const u8 *)(hdr + 1);
	struct aes_cmac_key key;
	struct aes_cmac_ctx ctx;
	u8 aad[AAD_LEN];

	/* BIP authenticates the masked frame control and three addresses. */
	aad[0] = hdr->i_fc[0];
	aad[1] = hdr->i_fc[1] & ~(IEEE80211_FC1_RETRY | IEEE80211_FC1_PWR_MGT |
				  IEEE80211_FC1_MORE_DATA);
	memcpy(aad + 2, hdr->i_addr_all, 3 * QDF_MAC_ADDR_SIZE);

	aes_cmac_preparekey(&key, igtk, AES_KEYSIZE_128);
	aes_cmac_init(&ctx, &key);
	aes_cmac_update(&ctx, aad, sizeof(aad));
	aes_cmac_update(&ctx, body, end - body - sizeof(zero_mic));
	aes_cmac_update(&ctx, zero_mic, sizeof(zero_mic));
	aes_cmac_final(&ctx, mic);
	aes_cmac_zeroize_key(&key);
}

uint8_t cds_get_mmie_size(void)
{
	return sizeof(struct ieee80211_mmie);
}

/*--------------------------------------------------------------------------

   \brief cds_increase_seq() - Increase the IPN aka Sequence number by one unit

   The cds_increase_seq() function increases the IPN by one unit.

   \param ipn - pointer to the IPN aka Sequence number [6 bytes]

   --------------------------------------------------------------------------*/
static void cds_increase_seq(uint8_t *ipn)
{
	uint64_t value = 0;

	if (ipn) {
		value = (0xffffffffffff) & (*((uint64_t *) ipn));
		value = value + 1;
		qdf_mem_copy(ipn, &value, IEEE80211_MMIE_IPNLEN);
	}
}

/**
 * cds_attach_mmie() - Add a management MIC information element
 * @igtk: Integrity group temporal key
 * @ipn: Current integrity packet number, updated on success
 * @key_id: Key identifier written to the MMIE
 * @frm: Management frame including space for the MMIE
 * @efrm: End of the management frame
 * @frame_len: Total frame length including the MMIE
 *
 * Return: true when the MMIE was added or false for an invalid frame size.
 */
bool cds_attach_mmie(u8 *igtk, u8 *ipn, u16 key_id, u8 *frm, u8 *efrm,
		     u16 frame_len)
{
	struct ieee80211_mmie *mmie;
	struct ieee80211_frame *wh = (struct ieee80211_frame *)frm;
	u8 mic[AES_BLOCK_SIZE];

	if (efrm - frm != frame_len || frame_len < sizeof(*wh) + sizeof(*mmie)) {
		cds_err("Invalid frame length");
		return false;
	}
	mmie = (struct ieee80211_mmie *)(efrm - sizeof(*mmie));

	/* Copy Element id */
	mmie->element_id = WLAN_ELEMID_MMIE;

	/* Copy Length */
	mmie->length = sizeof(*mmie) - 2;

	/* Copy Key id */
	mmie->key_id = key_id;

	cds_increase_seq(ipn);
	qdf_mem_copy(mmie->sequence_number, ipn, IEEE80211_MMIE_IPNLEN);
	cds_cmac_calc_mic(igtk, wh, efrm, mic);

	cds_debug("CMAC(T)= %02X %02X %02X %02X %02X %02X %02X %02X",
		  mic[0], mic[1], mic[2], mic[3],
		  mic[4], mic[5], mic[6], mic[7]);
	qdf_mem_copy(mmie->mic, mic, IEEE80211_MMIE_MICLEN);

	return true;
}

bool
cds_is_mmie_valid(uint8_t *igtk, uint8_t *ipn, uint8_t *frm, uint8_t *efrm)
{
	struct ieee80211_mmie *mmie;
	struct ieee80211_frame *wh = (struct ieee80211_frame *)frm;
	u8 *rx_ipn, mic[AES_BLOCK_SIZE];

	/* Check if frame is invalid length */
	if (efrm < frm || efrm - frm < sizeof(*wh) + sizeof(*mmie)) {
		cds_err("Invalid frame length");
		return false;
	}

	mmie = (struct ieee80211_mmie *)(efrm - sizeof(*mmie));

	/* Check Element ID */
	if ((mmie->element_id != WLAN_ELEMID_MMIE) ||
	    (mmie->length != (sizeof(*mmie) - 2))) {
		cds_err("IE is not Mgmt MIC IE or Invalid length");
		/* IE is not Mgmt MIC IE or invalid length */
		return false;
	}

	/* Validate IPN */
	rx_ipn = mmie->sequence_number;
	if (qdf_mem_cmp(rx_ipn, ipn, CMAC_IPN_LEN) <= 0) {
		/* Replay error */
		cds_err("Replay error mmie ipn %02X %02X %02X %02X %02X %02X"
			  " drvr ipn %02X %02X %02X %02X %02X %02X",
			  rx_ipn[0], rx_ipn[1], rx_ipn[2], rx_ipn[3], rx_ipn[4],
			  rx_ipn[5], ipn[0], ipn[1], ipn[2], ipn[3], ipn[4],
			  ipn[5]);
		return false;
	}

	cds_cmac_calc_mic(igtk, wh, efrm, mic);

	cds_err("CMAC(T)= %02X %02X %02X %02X %02X %02X %02X %02X",
		mic[0], mic[1], mic[2], mic[3],
		mic[4], mic[5], mic[6], mic[7]);

	if (qdf_mem_cmp(mic, mmie->mic, CMAC_TLEN) != 0) {
		/* MMIE MIC mismatch */
		cds_err("BC/MC MGMT frame MMIE MIC check Failed"
			  " rmic %02X %02X %02X %02X %02X %02X %02X %02X"
			  " cmic %02X %02X %02X %02X %02X %02X %02X %02X",
			  mmie->mic[0], mmie->mic[1], mmie->mic[2],
			  mmie->mic[3], mmie->mic[4], mmie->mic[5],
			  mmie->mic[6], mmie->mic[7], mic[0], mic[1], mic[2],
			  mic[3], mic[4], mic[5], mic[6], mic[7]);
		return false;
	}

	/* Update IPN */
	qdf_mem_copy(ipn, rx_ipn, CMAC_IPN_LEN);

	return true;
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(4, 4, 0))
uint8_t cds_get_gmac_mmie_size(void)
{
	return sizeof(struct ieee80211_mmie_16);
}
#else
uint8_t cds_get_gmac_mmie_size(void)
{
	return 0;
}
#endif

/**
 * ipn_swap: Swaps ipn
 * @d: destination pointer
 * @s: source pointer
 *
 * Return: None
 */
static inline void ipn_swap(u8 *d, const u8 *s)
{
	*d++ = s[5];
	*d++ = s[4];
	*d++ = s[3];
	*d++ = s[2];
	*d++ = s[1];
	*d = s[0];
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(4, 4, 0))
bool cds_is_gmac_mmie_valid(uint8_t *igtk, uint8_t *ipn, uint8_t *frm,
			    uint8_t *efrm, uint16_t key_length)
{
	struct ieee80211_mmie_16 *mmie;
	struct ieee80211_frame *wh;
	uint8_t rx_ipn[6], aad[AAD_LEN];
	uint8_t mic[IEEE80211_MMIE_GMAC_MICLEN] = {0};
	uint16_t data_len;
	uint8_t gmac_nonce[GMAC_NONCE_LEN];
	uint8_t iv[AES_BLOCK_SIZE] = {0};
	int ret;

	/* Check if frame is invalid length */
	if ((efrm < frm) || ((efrm - frm) < sizeof(*wh))) {
		cds_err("Invalid frame length");
		return false;
	}

	mmie = (struct ieee80211_mmie_16 *)(efrm - sizeof(*mmie));

	/* Check Element ID */
	if ((mmie->element_id != WLAN_ELEMID_MMIE) ||
	    (mmie->length != (sizeof(*mmie) - 2))) {
		cds_err("IE is not Mgmt MIC IE or Invalid length");
		/* IE is not Mgmt MIC IE or invalid length */
		return false;
	}

	/* Validate IPN */
	ipn_swap(rx_ipn, mmie->sequence_number);
	if (qdf_mem_cmp(rx_ipn, ipn, IEEE80211_MMIE_IPNLEN) <= 0) {
		/* Replay error */
		cds_debug("Replay error mmie ipn %02X %02X %02X %02X %02X %02X"
			  " drvr ipn %02X %02X %02X %02X %02X %02X",
			  rx_ipn[0], rx_ipn[1], rx_ipn[2], rx_ipn[3], rx_ipn[4],
			  rx_ipn[5], ipn[0], ipn[1], ipn[2], ipn[3], ipn[4],
			  ipn[5]);
		return false;
	}

	/* Construct AAD */
	wh = (struct ieee80211_frame *)frm;

	/* Generate AAD: FC(masked) || A1 || A2 || A3 */
	/* FC type/subtype */
	aad[0] = wh->i_fc[0];
	/* Mask FC Retry, PwrMgt, MoreData flags to zero */
	aad[1] = wh->i_fc[1] & ~(IEEE80211_FC1_RETRY | IEEE80211_FC1_PWR_MGT |
				 IEEE80211_FC1_MORE_DATA);
	/* A1 || A2 || A3 */
	qdf_mem_copy(aad + 2, wh->i_addr_all, 3 * QDF_MAC_ADDR_SIZE);

	data_len = efrm - (uint8_t *) (wh + 1) - IEEE80211_MMIE_GMAC_MICLEN;

	/* IV */
	qdf_mem_copy(gmac_nonce, wh->i_addr2, QDF_MAC_ADDR_SIZE);
	qdf_mem_copy(gmac_nonce + QDF_MAC_ADDR_SIZE, rx_ipn,
		     IEEE80211_MMIE_IPNLEN);
	qdf_mem_copy(iv, gmac_nonce, GMAC_NONCE_LEN);
	iv[AES_BLOCK_SIZE - 1] = 0x01;

	ret = qdf_crypto_aes_gmac(igtk, key_length, iv, aad,
				     (uint8_t *) (wh + 1), data_len, mic);
	if (ret) {
		cds_err("qdf_crypto_aes_gmac failed %d", ret);
		return false;
	}

	if (qdf_mem_cmp(mic, mmie->mic, IEEE80211_MMIE_GMAC_MICLEN) != 0) {
		/* MMIE MIC mismatch */
		cds_debug("BC/MC MGMT frame MMIE MIC check Failed"
			  " rmic %02X %02X %02X %02X %02X %02X %02X %02X"
			  " %02X %02X %02X %02X %02X %02X %02X %02X",
			  mmie->mic[0], mmie->mic[1], mmie->mic[2],
			  mmie->mic[3], mmie->mic[4], mmie->mic[5],
			  mmie->mic[6], mmie->mic[7], mmie->mic[8],
			  mmie->mic[9], mmie->mic[10], mmie->mic[11],
			  mmie->mic[12], mmie->mic[13], mmie->mic[14],
			  mmie->mic[15]);
		return false;
	}

	/* Update IPN */
	qdf_mem_copy(ipn, rx_ipn, IEEE80211_MMIE_IPNLEN);

	return true;
}
#else
bool cds_is_gmac_mmie_valid(uint8_t *igtk, uint8_t *ipn, uint8_t *frm,
			    uint8_t *efrm, uint16_t key_length)
{
	return false;
}
#endif

#endif /* WLAN_FEATURE_11W */

uint32_t cds_chan_to_freq(uint8_t chan)
{
	if (chan < CDS_24_GHZ_CHANNEL_14)       /* ch 0 - ch 13 */
		return CDS_24_GHZ_BASE_FREQ + chan * CDS_CHAN_SPACING_5MHZ;
	else if (chan == CDS_24_GHZ_CHANNEL_14) /* ch 14 */
		return CDS_CHAN_14_FREQ;
	else if (chan < CDS_24_GHZ_CHANNEL_27)  /* ch 15 - ch 26 */
		return CDS_CHAN_15_FREQ +
		       (chan - CDS_24_GHZ_CHANNEL_15) * CDS_CHAN_SPACING_20MHZ;
	else if (chan == CDS_5_GHZ_CHANNEL_170)
		return CDS_CHAN_170_FREQ;
	else
		return CDS_5_GHZ_BASE_FREQ + chan * CDS_CHAN_SPACING_5MHZ;
}

uint8_t cds_freq_to_chan(uint32_t freq)
{
	uint8_t chan;

	if (freq > CDS_24_GHZ_BASE_FREQ && freq < CDS_CHAN_14_FREQ)
		chan = ((freq - CDS_24_GHZ_BASE_FREQ) / CDS_CHAN_SPACING_5MHZ);
	else if (freq == CDS_CHAN_14_FREQ)
		chan = CDS_24_GHZ_CHANNEL_14;
	else if ((freq > CDS_24_GHZ_BASE_FREQ) && (freq < CDS_5_GHZ_BASE_FREQ))
		chan = (((freq - CDS_CHAN_15_FREQ) / CDS_CHAN_SPACING_20MHZ) +
			CDS_24_GHZ_CHANNEL_15);
	else
		chan = (freq - CDS_5_GHZ_BASE_FREQ) / CDS_CHAN_SPACING_5MHZ;
	return chan;
}

enum cds_band_type cds_chan_to_band(uint32_t chan)
{
	if (chan <= CDS_24_GHZ_CHANNEL_14)
		return CDS_BAND_2GHZ;

	return CDS_BAND_5GHZ;
}

void cds_copy_hlp_info(struct qdf_mac_addr *input_dst_mac,
		       struct qdf_mac_addr *input_src_mac,
		       uint16_t input_hlp_data_len,
		       uint8_t *input_hlp_data,
		       struct qdf_mac_addr *output_dst_mac,
		       struct qdf_mac_addr *output_src_mac,
		       uint16_t *output_hlp_data_len,
		       uint8_t *output_hlp_data)
{
	if (!input_hlp_data_len) {
		cds_debug("Input HLP data len zero\n");
		return;
	}

	if (!input_dst_mac) {
		cds_debug("HLP destination mac NULL");
		return;
	}

	if (!input_src_mac) {
		cds_debug("HLP source mac NULL");
		return;
	}
	qdf_copy_macaddr(output_dst_mac, input_dst_mac);
	qdf_copy_macaddr(output_src_mac, input_src_mac);
	*output_hlp_data_len = input_hlp_data_len;
	qdf_mem_copy(output_hlp_data, input_hlp_data, input_hlp_data_len);
}
