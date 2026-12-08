/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CAMSS_ICP_H
#define CAMSS_ICP_H

struct camss_icp;
struct camss_icp_caps;

int camss_icp_open(struct camss_icp *icp, struct camss_icp_caps *caps);
void camss_icp_close(struct camss_icp *icp);

#endif
