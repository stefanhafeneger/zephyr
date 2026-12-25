/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 USB device controller (UIB device function).
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F): 6.4 and 6.7
 * (USB 2.0 device), 10.9-10.13 (UIB registers), 5.5 and 10.25 (DMA
 * sockets). GCTL_CONTROL's bits and the order of the bring-up steps are
 * from the FX3 SDK's boot firmware (cyfx3usb.c) and register headers;
 * the USB 2.0 PHY tuning is the value the SDK library's CyFx3Usb2PhySetup
 * writes, in the TRM's PHY_CONF fields.
 *
 * Endpoint data moves through DMA: endpoint n IN is socket n of the UIB
 * (egress) adapter, endpoint n OUT socket n of the UIBIN (ingress)
 * adapter. Each request is one DMA buffer, which the controller splits
 * into packets. EP0 starts one buffer at a time. A data endpoint's
 * socket runs over a circular chain of CONFIG_UDC_INFINEON_FX3_DESCRIPTORS
 * descriptors and is not stopped between requests: a request is handed
 * over by filling the next descriptor and sending the socket an event,
 * and completed when the descriptor is written back (TRM 5.6.1). The next
 * request is then ready while one is on the bus, which isochronous
 * endpoints need at high speed (one packet per 125 us microframe).
 *
 * Control transfers: on a SETUP packet (DEV_CTL_INTR.SUDAV) the
 * controller NAKs the data and status stages until DEV_CS.SETUP_CLR_BUSY
 * is set. The driver sets it when the stack queues the data or status
 * stage, or the stall. The status stage after Data IN is done by the
 * controller (out_ack). SET_ADDRESS is handled entirely by the controller
 * and never reported (TRM 6.7.9, DEV_CTL_INTR.SUTOK); the driver sees the
 * new DEV_CS.DEVICEADDR at the next SETUP and first hands the stack an
 * equivalent SET_ADDRESS request, whose status stage it then completes.
 *
 * Bulk and interrupt endpoints 1-15: enabling one sets its packet size
 * in the endpoint memory, then type, payload and VALID in DEV_EPx_CS
 * (the SDK's order), and resets its data toggle through DEV_TOGGLE (TRM
 * 10.11.5), as also after a halt is cleared. An OUT buffer ends when it
 * is full or on a short packet.
 *
 * VBUS: GCTL_IOPOWER.VBUS shows it, and a change sets
 * GCTL_IOPOWER_INTR.VBUS (write 1 to clear), reported on the GCTL_POWER
 * interrupt when unmasked (TRM 10.4.7-10.4.9).
 *
 * Isochronous endpoints: ISOINPKS in DEV_EPx_CS is the number of packets
 * per microframe, more than one only on EP3 and EP7 (TRM 10.11.6, and
 * the SDK's CyU3PSetEpConfig), and 0 for other types, so interrupt
 * endpoints have one packet per microframe.
 *
 * Start of frame (DEV_CTL_INTR.SOF, every microframe at high speed) is
 * reported only with CONFIG_UDC_ENABLE_SOF.
 *
 * SuperSpeed (devicetree maximum-speed = "super-speed"; TRM 6.8-6.9,
 * 10.15-10.16): enabling the controller turns the USB 3.0 PHY and link on
 * instead of the USB 2.0 ones. Beyond the TRM's steps this takes the
 * boot firmware's values for the MPLL, the TX trim and the LMP timers,
 * and, from a disassembly of the SDK library (described, not copied),
 * the link timers its CyFx3Usb3LnkSetup sets and five writes through
 * the PHY's register port (LNK_PHY_CR_*, not in the TRM); whether all of
 * these are needed has not been tested. After link training the host
 * sends its LMP Port Capability and Port Configuration; the driver must
 * answer the latter (PROT_LMP_PORT_CONFIGURATION_TX.LMP_SEND, from the
 * SDK header) or the link drops. EP0 must be typed as control in
 * PROT_EPI/EPO_CS2[0] at connect and after each warm or hot reset
 * (LNK_INTR.LTSSM_RESET), which the stack also sees as a bus reset.
 * SETUP packets come with PROT_INTR.SUTOK, and PROT_CS.SS_SETUP_CLR_BUSY
 * lets the data and status stages go on; SET_ADDRESS is again done by
 * the controller (address in PROT_CS).
 *
 * When the USB 3.0 link gives up with VBUS present, or the host's LMP
 * exchange times out, the driver turns the USB 3.0 PHY and link off and
 * connects at USB 2.0 (TRM 6.9.3; the boot firmware's triggers). Like
 * the boot firmware it then tries USB 3.0 again at later USB 2.0 bus
 * resets, with the USB 2.0 connection kept up meanwhile, until 5 tries
 * in a row have failed; and it starts over with USB 3.0 when VBUS goes
 * away (untested: this kit is powered from VBUS).
 *
 * At SuperSpeed, isochronous timestamp packets are reported as SOF.
 * The host's request for U3 is always accepted, and the link reaching
 * U3 and coming back to U0 are reported as suspend and resume (the boot
 * firmware does the same). In U3 the PHY's RX_VALID is forced off (from the
 * SDK), or the Recovery that a host's wake starts does not get to U0.
 *
 * The host's requests for U1 and U2 are answered by policy (TRM
 * 10.15.13): always accepted (YES_U1/U2) or always rejected (NO_U1/U2).
 * Left to the driver (the default) they are rejected: when the controller
 * decided (AUTO_U1/U2), with a Linux host the link went to U2, and after
 * about 2.5 s there the Recovery back to U0 ended in SS.Inactive, over
 * and over. A Force_LinkPM_Accept from the host overrides the policy with
 * accept until the host clears it (PROT_LMP_RECEIVED, from the SDK header;
 * the boot firmware does the same). The device can ask for U1 or U2 from U0
 * (TX_U1/U2) and for U0 from U1 or U2 (EXIT_LP). The link entering U1 or
 * U2 and coming back to U0 is reported as UDC_EVT_SS_LINK_STATE, with
 * the state the link is in when the thread runs, so a short excursion can
 * be reported once. The boot firmware's extra U1/U2 handling (NAK all
 * endpoints in U1/U2, reject Ux for a while after an exit, PHY RX_VALID
 * in U2) is not done, and may be what leaving U2 needs.
 *
 * Remote wakeup at USB 2.0 drives resume signalling for 12 ms. At
 * SuperSpeed, host_wakeup leaves U3 with LNK_DEVICE_POWER_CONTROL.EXIT_LP
 * (U3 wakeup LFPS, then Recovery to U0), and function_wake sends a Device
 * Notification TP of type Function Wake, through TP registers the TRM does
 * not document (from the SDK library's CyFx3Usb3SendTP). Tested with a
 * Raspberry Pi 5 (Linux 6.18) as host. With a Mac's root port the link
 * stays in U3: the controller never detects the host's LFPS answer
 * (LNK_LFPS_OBSERVE stays 0) and the port drops to SS.Inactive. The SDK's
 * own firmware (CyU3PUsbSetLinkPowerState(CyU3PUsbLPM_U0)) fails the same
 * way there.
 *
 * SuperSpeed bulk streams (CONFIG_UDC_INFINEON_FX3_MAX_STREAMS): each
 * stream of an endpoint gets a DMA socket of its own, mapped to the
 * endpoint and stream ID with PROT_EPI/EPO_MAPPED_STREAM (TRM 10.16.14):
 * stream 1 the endpoint's socket (as the SDK maps it), the others the
 * sockets reserved at the top. Each socket runs its own ring, and queued
 * requests are sorted onto the rings by stream ID, so that one stream
 * waiting for the host does not hold up the others. Streams the host asks
 * for that are not mapped are answered with NRDY by the controller. A
 * queued OUT request lets the controller start its stream (ERDY), so a
 * class queues OUT requests only on streams the host has made active
 * (USB 3.2 8.12.1.4.3.4); a host that has not set the stream up may treat
 * it as an error (xHCI 4.12.2.1).
 *
 * USB 2.0 test modes are set in DEV_CS on SET_FEATURE(TEST_MODE).
 */

#include "udc_common.h"

#include <string.h>
#include <zephyr/cache.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <fx3_dma.h>

LOG_MODULE_REGISTER(udc_infineon_fx3, CONFIG_UDC_DRIVER_LOG_LEVEL);

#define DT_DRV_COMPAT infineon_fx3_udc

/* GCTL (TRM 10.4; GCTL_CONTROL from the SDK's gctlaon_regs.h) */
#define GCTL_CONTROL               0xE0050000U
#define GCTL_CONTROL_ANALOG_SWITCH BIT(18) /* 1: D+/D- to the SWD pads */
#define GCTL_CONTROL_USB_POWER_EN  BIT(21) /* USB PHY regulators */
#define GCTL_IOPOWER               0xE0051030U
#define GCTL_IOPOWER_INTR          0xE0051034U
#define GCTL_IOPOWER_INTR_MASK     0xE0051038U
#define GCTL_IOPOWER_VBUS          BIT(10)
#define GCTL_UIB_CORE_CLK          0xE0052008U
#define UIB_CLK_EN                 BIT(31)
#define UIB_CLK_PCLK_SRC(x)        ((uint32_t)(x) << 2)
#define UIB_CLK_EPMCLK_SRC(x)      ((uint32_t)(x) << 0)
#define UIB_CLK_SRC_USB2_PHY       0U /* 480 MHz / 4 */
#define UIB_CLK_SRC_USB3_PHY       1U /* 125 MHz */
#define UIB_CLK_SRC_BUS            2U

/* UIB registers, offsets from the first reg range (TRM 10.9-10.13) */
#define UIB_INTR              0x0000U
#define UIB_INTR_MASK         0x0004U
#define UIB_INTR_DEV_EP       BIT(4)
#define UIB_INTR_DEV_CTL      BIT(5)
#define UIB_INTR_LNK          BIT(8)
#define UIB_INTR_PROT         BIT(9)
#define PHY_CLK_AND_TEST      0x1008U
#define PHY_CONF              0x100CU
#define PHY_CONF_PREEMDEPTH   BIT(23)
#define PHY_CONF_ENPRE        BIT(22)
#define PHY_CONF_HSDRVSLOPE   GENMASK(8, 5)
#define PHY_DATABUS16_8       BIT(0)
#define PHY_VLOAD             BIT(4)
#define PHY_SUSPEND_N         BIT(29)
#define PHY_EN_SWITCH         BIT(31)
#define DEV_CS                0x1400U
#define DEV_CS_ADDR           GENMASK(22, 16)
#define DEV_CS_TEST_MODE      GENMASK(25, 23)
#define DEV_CS_SETUP_CLR_BUSY BIT(26)
#define DEV_PWR_CS            0x1408U
#define DEV_PWR_SIGRSUME      BIT(0)
#define DEV_PWR_DISCON        BIT(3)
#define DEV_PWR_HSM           BIT(7)
#define DEV_SETUPDAT0         0x140CU
#define DEV_SETUPDAT1         0x1410U
#define DEV_TOGGLE            0x1414U
#define TOGGLE_EP             GENMASK(3, 0)
#define TOGGLE_IO             BIT(4)
#define TOGGLE_R              BIT(5)
#define TOGGLE_VALID          BIT(8)
#define DEV_EPI_CS(n)         (0x1418U + 4U * (n))
#define DEV_EPI_XFER_CNT(n)   (0x1458U + 4U * (n))
#define DEV_EPO_CS(n)         (0x1498U + 4U * (n))
#define DEV_EPO_XFER_CNT(n)   (0x14D8U + 4U * (n))
#define EP_PAYLOAD            GENMASK(9, 0)
#define EP_TYPE               GENMASK(11, 10)
#define EP_ISOINPKS           GENMASK(13, 12)
#define EP_VALID              BIT(14)
#define EP_STALL              BIT(16)
#define DEV_CTL_INTR_MASK     0x1518U
#define DEV_CTL_INTR          0x151CU
#define CTL_SOF               BIT(1)
#define CTL_SUSP              BIT(2)
#define CTL_URESET            BIT(3)
#define CTL_HSGRANT           BIT(4)
#define CTL_SUDAV             BIT(6)
#define CTL_URESUME           BIT(8)
#define DEV_EP_INTR_MASK      0x1520U
#define DEV_EP_INTR           0x1524U
#define OTG_CTRL              0x180CU
#define OTG_DEV_ENABLE        BIT(13)
#define OTG_SSDEV_ENABLE      BIT(14)
#define OTG_SSEPM_ENABLE      BIT(15)
#define IEPM_CS               0x1C04U
#define IEPM_EPM_FLUSH        BIT(28)
#define IEPM_EPM_MUX_RESET    BIT(29)
#define EEPM_ENDPOINT(n)      (0x1C40U + 4U * (n))
#define IEPM_ENDPOINT(n)      (0x1C80U + 4U * (n))
#define EPM_SOCKET_FLUSH      BIT(31)
#define EHCI_PORTSC           0x2074U
#define PORTSC_WKOC_E         BIT(22)
#define UIB_POWER             0x7F04U
#define UIB_POWER_ACTIVE      BIT(0)
#define UIB_POWER_RESETN      BIT(31)

/* USB 3.0 link layer (TRM 10.15) */
#define LNK_CONF                 0x3000U
#define LNK_EPM_FIRST_DELAY      GENMASK(15, 12)
#define LNK_LDN_DETECTION        BIT(9)
#define LNK_INTR                 0x3004U
#define LNK_INTR_MASK            0x3008U
#define LNK_STATE_CHG            BIT(0)
#define LNK_LGO_U3               BIT(7) /* host asks for U3 (suspend) */
#define LNK_CONNECT              BIT(15)
#define LNK_DISCONNECT           BIT(16)
#define LNK_RESET                BIT(17)
#define LNK_PHY_CONF             0x301CU
#define PHY_CONF_TERM_OFF        0x20000001U /* terminations overridden to removed */
#define PHY_CONF_TERM_ON         0xE0000001U /* terminations enabled and present */
#define LNK_PHY_MPLL_STATUS      0x302CU
#define MPLL_SDK                 0x00310018U /* boot firmware's value */
#define MPLL_SSC_EN              BIT(10)
#define LNK_PHY_TX_TRIM          0x303CU
#define TX_TRIM_SDK              0x0B569011U /* SDK: 900 mV amplitude, de-emphasis 17 */
#define LNK_DEVICE_POWER_CONTROL 0x3050U
#define PWR_TX_U1                BIT(0) /* send LGO_U1 */
#define PWR_TX_U2                BIT(1) /* send LGO_U2 */
#define PWR_TX_LAU               BIT(7) /* accept the requested power state */
#define PWR_EXIT_LP              BIT(9) /* leave U1, U2 or U3 */
#define PWR_AUTO_U1              BIT(26)
#define PWR_AUTO_U2              BIT(27)
#define PWR_NO_U1                BIT(28)
#define PWR_NO_U2                BIT(29)
#define PWR_YES_U1               BIT(30)
#define PWR_YES_U2               BIT(31)
#define LNK_LTSSM_STATE          0x3054U
#define LTSSM_STATE              GENMASK(5, 0)
#define LTSSM_OVERRIDE_EN        BIT(12) /* with value 0: SS.Disabled */
#define LTSSM_POLLING_LFPS       0x08U
#define LTSSM_POLLING_RXEQ       0x09U
#define LTSSM_U0                 0x10U
#define LTSSM_U1                 0x11U
#define LTSSM_U2                 0x12U
#define LTSSM_U3                 0x13U
#define U3_EXIT_TIMEOUT_US       20000U
#define LNK_COMPLIANCE_PATTERN_8 0x3158U
#define CP8_LFPS                 BIT(11)
/* Not in the TRM: the USB 3.0 PHY's register port (see the top) */
#define LNK_PHY_CR_CTRL          0x3024U
#define CR_CAP_ADDR              BIT(16)
#define CR_CAP_DATA              BIT(17)
#define CR_WRITE                 BIT(19)
#define LNK_PHY_CR_STATUS        0x3028U
#define CR_ACK                   BIT(16)

/* USB 3.0 protocol layer (TRM 10.16) */
#define PROT_CS                 0x3400U
#define PROT_CS_ADDR            GENMASK(6, 0)
#define PROT_CS_SETUP_CLR_BUSY  BIT(16)
#define PROT_INTR               0x3404U
#define PROT_INTR_MASK          0x3408U
#define PROT_LMP_RCV            BIT(0) /* an LMP came in (SDK header) */
#define PROT_LMP_PORT_CAP       BIT(2)
#define PROT_LMP_PORT_CFG       BIT(3)
#define PROT_TIMEOUT_PORT_CAP   BIT(4)
#define PROT_TIMEOUT_PORT_CFG   BIT(5)
#define PROT_ITP                BIT(8) /* isochronous timestamp packet */
#define PROT_SUTOK              BIT(9)
#define PROT_LMP_PORT_CAP_TIMER 0x3418U
#define PROT_LMP_PORT_CFG_TIMER 0x341CU
#define LMP_TIMER_18_5US        0x908U
#define LMP_TX_DISABLE          BIT(31)
#define LMP_RX_DISABLE          BIT(15)
#define PROT_SETUPDAT0          0x3438U
#define PROT_SETUPDAT1          0x343CU
#define PROT_LMP_RECEIVED       0x345CU /* fields from the SDK header */
#define LMP_FORCE_LINKPM_ACCEPT BIT(8)
/*
 * Transaction packet sending, from the SDK library's CyFx3Usb3SendTP: the
 * three TP words at 0x3450 to 0x3458 (not in the TRM or the SDK headers),
 * sent by bit 31 of PROT_LMP_OVERRIDE (SDK header; not in the TRM).
 */
#define PROT_TP_DW(n)           (0x3450U + 4U * (n))
#define PROT_LMP_OVERRIDE       0x3460U
#define LMP_OVERRIDE_TP_SEND    BIT(31)
#define TP_TYPE                 0x04U /* DW0 Type: transaction packet */
#define TP_DEV_ADDR             GENMASK(31, 25)
#define TP_SUBTYPE_DEV_NOTIF    0x06U /* DW1 SubType */
#define TP_NOTIF_TYPE           GENMASK(7, 4)
#define TP_NOTIF_FUNCTION_WAKE  0x01U
#define TP_NOTIF_IFACE          GENMASK(15, 8)
#define TP_SEND_TIMEOUT_US      100U
#define PROT_LMP_PORT_CFG_TX    0x3470U /* SDK header; not in the TRM */
#define LMP_SEND                BIT(31)
#define PROT_EPI_MAPPED_STREAM(n) (0x35C0U + 4U * (n)) /* per socket */
#define PROT_EPO_MAPPED_STREAM(n) (0x36C0U + 4U * (n))
#define MAP_ENABLE                BIT(31)
#define MAP_UNMAP                 BIT(30)
#define MAP_UNMAPPED              BIT(29)
#define MAP_EP                    GENMASK(19, 16)
#define MAP_STREAM                GENMASK(15, 0)
#define PROT_EPI_CS1(n)         (0x3500U + 4U * (n))
#define PROT_EPI_CS2(n)         (0x3540U + 4U * (n))
#define PROT_EPO_CS1(n)         (0x3600U + 4U * (n))
#define PROT_EPO_CS2(n)         (0x3640U + 4U * (n))
#define SSEP_VALID              BIT(0)
#define SSEP_STALL              BIT(2)
#define SSEP_STREAM_EN            BIT(3)
#define SSEP_STREAM_ERR_STALL     BIT(5) /* stall on a stream error, as the SDK sets it */
#define SSEP_CS2_EP0            0x43U /* type control (SDK's value) */
#define SSEP_CS2_TYPE           GENMASK(1, 0) /* 0 iso, 1 interrupt, 2 bulk */
#define SSEP_CS2_ISOINPKS       GENMASK(7, 2) /* packets per service interval */
#define SSEP_CS2_MAXBURST       GENMASK(11, 8) /* packets per burst, minus one */
#define PROT_SEQ_NUM            0x3440U
#define SEQ_ENDPOINT            GENMASK(3, 0)
#define SEQ_DIR_IN              BIT(4)
#define SEQ_WRITE               BIT(30)
#define SEQ_VALID               BIT(31)

/* DMA sockets: offsets from either reg range */
#define SCK_BASE        0x8000U
#define SCK_GLOBAL_INTR 0xFF00U

#define EP0_MPS     64U
#define EP0_SS_MPS  512U
#define NUM_EPS_MAX 16U
/* Streams per stream endpoint, and the sockets streams 2 and up take */
#define NUM_STREAMS BIT(CONFIG_UDC_INFINEON_FX3_MAX_STREAMS)
#define STREAM_SCKS (NUM_STREAMS - 1U)
#define RING        CONFIG_UDC_INFINEON_FX3_DESCRIPTORS
#define DCACHE_BYTES KB(8) /* the ARM926's data cache (TRM 001-76074, 1.4.1) */

#define DEV_CTL_EVENTS                                                                             \
	(CTL_SUSP | CTL_URESET | CTL_HSGRANT | CTL_SUDAV | CTL_URESUME |                           \
	 (IS_ENABLED(CONFIG_UDC_ENABLE_SOF) ? CTL_SOF : 0U))

/* Thread events */
enum {
	EVT_SETUP = BIT(0),
	EVT_RESET = BIT(1),
	EVT_SUSPEND = BIT(2),
	EVT_RESUME = BIT(3),
	EVT_HSGRANT = BIT(4),
	EVT_EP = BIT(5), /* see ep_queued, ep_done and ep_err */
	EVT_VBUS = BIT(6),
	EVT_FALLBACK = BIT(7), /* USB 3.0 link failed, go on at USB 2.0 */
	EVT_SS_LINK = BIT(8),  /* the link entered or left U1 or U2 */
};

#define EVT_ALL GENMASK(8, 0)

/* USB 3.0 failures in a row before staying at USB 2.0 */
#define UDC_FX3_SS_TRIES 5U

struct udc_fx3_config {
	uintptr_t uib;
	uintptr_t uibin;
	size_t num_of_eps;
	struct udc_ep_config *ep_cfg_in;
	struct udc_ep_config *ep_cfg_out;
	void (*irq_config)(void);
	unsigned int irq[3]; /* USB_DMA, USB_CORE, GCTL_POWER */
	void (*make_thread)(const struct device *dev);
	bool hs;
	bool ss;
};

/*
 * A data endpoint's socket runs over a circular chain of descriptors and is
 * never stopped between requests (TRM 5.6.1): a request is handed over by
 * filling the next descriptor and sending the socket an event, so that up
 * to RING requests are in the hardware at once.
 */
struct udc_fx3_ring {
	uint16_t dscr[RING];
	/* Request of each slot; NULL for the data part of an IN with a ZLP */
	struct net_buf *buf[RING];
	uint8_t head;  /* next slot to fill */
	uint8_t tail;  /* oldest slot in the hardware */
	uint8_t count; /* slots in the hardware */
	/* Bytes in slots of an IN request that is still in the queue */
	size_t sent;
	/* Endpoint the socket serves, and its stream (0 without streams) */
	uint8_t owner;
	uint16_t stream;
	/* A stream's requests waiting for a free slot */
	sys_slist_t pending;
};

struct udc_fx3_data {
	struct k_thread thread_data;
	struct k_event events;
	/* SETUP packet copied by the interrupt, valid with EVT_SETUP */
	uint32_t setup[2];
	/*
	 * Per endpoint, bit n for OUT n and bit 16 + n for IN n: a request
	 * was queued, the socket finished its buffer, the socket failed.
	 */
	atomic_t ep_queued;
	atomic_t ep_done;
	atomic_t ep_err;
	/* EP0's DMA descriptors, [0] OUT, [1] IN */
	uint16_t ep0_dscr[2];
	/* The data sockets' rings, [0] OUT, [1] IN; index 0 unused */
	struct udc_fx3_ring ring[2][NUM_EPS_MAX];
	uint8_t addr;
	bool speed_hs;
	/* The USB 3.0 link is up (from LTSSM connect to disconnect) */
	bool speed_ss;
	/* LMP exchange: the host's port capability came, our response went */
	bool lmp_cap;
	bool lmp_cfg;
	uint8_t ltssm;
	/* The link went to U3 and has not come back to U0 */
	bool ss_suspended;
	/* The PHY's RX_VALID is forced off for U3 */
	bool rx_valid_off;
	/* Policies for the host's U1 and U2 requests (enum udc_ss_link_policy) */
	uint8_t u1_policy;
	uint8_t u2_policy;
	/* The host sent Force_LinkPM_Accept */
	bool force_pm_accept;
	/* U0, U1 or U2 as last seen (enum udc_ss_link_state) */
	uint8_t ss_link;
	/* LNK_PHY_MPLL_STATUS before the USB 3.0 setup changed it */
	uint32_t mpll_reset;
	/* USB 3.0 failures since the last USB 3.0 connection */
	uint8_t ss_fails;
	/* Try USB 3.0 again at the next USB 2.0 bus reset */
	bool ss_retry;
	bool setup_acked;
	/* The status stage of a SET_ADDRESS the controller did itself */
	bool fake_status;
	/* The SETUP packet waits until the stack has finished that one */
	bool setup_deferred;
	/* UDC_EVT_RESET waits for the bus speed */
	bool reset_pending;
	/* VBUS as last reported to the stack */
	bool vbus;
};

static inline uint32_t uib_rd(const struct device *dev, uint32_t off)
{
	const struct udc_fx3_config *config = dev->config;

	return sys_read32(config->uib + off);
}

static inline void uib_wr(const struct device *dev, uint32_t off, uint32_t val)
{
	const struct udc_fx3_config *config = dev->config;

	sys_write32(val, config->uib + off);
}

static inline void uib_set(const struct device *dev, uint32_t off, uint32_t bits)
{
	uib_wr(dev, off, uib_rd(dev, off) | bits);
}

static inline void uib_clr(const struct device *dev, uint32_t off, uint32_t bits)
{
	uib_wr(dev, off, uib_rd(dev, off) & ~bits);
}

static inline uint32_t ep_bit(uint8_t ep)
{
	return USB_EP_DIR_IS_IN(ep) ? BIT(16U + USB_EP_GET_IDX(ep)) : BIT(USB_EP_GET_IDX(ep));
}

static inline uint8_t bit_ep(unsigned int bit)
{
	return (bit >= 16U) ? (USB_EP_DIR_IN | (bit - 16U)) : (USB_EP_DIR_OUT | bit);
}

static inline uint16_t ep0_dscr(const struct device *dev, uint8_t ep)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	return priv->ep0_dscr[USB_EP_DIR_IS_IN(ep) ? 1 : 0];
}

static inline struct udc_fx3_ring *ep_ring(const struct device *dev, uint8_t ep)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	return &priv->ring[USB_EP_DIR_IS_IN(ep) ? 1 : 0][USB_EP_GET_IDX(ep)];
}

/* Socket (as an endpoint address) of a stream; stream 0 or 1 is the endpoint's */
static inline uint8_t stream_sck(const struct device *dev, uint8_t ep, uint16_t stream)
{
	const struct udc_fx3_config *config = dev->config;

	if (stream <= 1U) {
		return ep;
	}

	return (ep & USB_EP_DIR_MASK) | (config->num_of_eps - STREAM_SCKS + stream - 2U);
}

/* The sockets of an endpoint: its own, or one per stream */
static size_t ep_scks(const struct device *dev, const struct udc_ep_config *cfg, uint8_t *scks)
{
	size_t n = MIN(BIT(cfg->ss_streams), NUM_STREAMS);

	if ((CONFIG_UDC_INFINEON_FX3_MAX_STREAMS == 0) || (cfg->ss_streams == 0U)) {
		scks[0] = cfg->addr;
		return 1U;
	}

	for (size_t i = 0; i < n; i++) {
		scks[i] = stream_sck(dev, cfg->addr, i + 1U);
	}

	return n;
}

static void udc_fx3_ep_busy_update(const struct device *dev, uint8_t ep)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, ep);
	uint8_t scks[NUM_STREAMS];
	size_t n = ep_scks(dev, cfg, scks);
	bool busy = false;

	for (size_t i = 0; i < n; i++) {
		struct udc_fx3_ring *r = ep_ring(dev, scks[i]);

		busy = busy || (r->count > 0U) || !sys_slist_is_empty(&r->pending);
	}
	udc_ep_set_busy(cfg, busy);
}

static inline uint32_t ep_cs(uint8_t ep)
{
	return USB_EP_DIR_IS_IN(ep) ? DEV_EPI_CS(USB_EP_GET_IDX(ep))
				    : DEV_EPO_CS(USB_EP_GET_IDX(ep));
}

static inline uintptr_t sck_base(const struct device *dev, uint8_t ep)
{
	const struct udc_fx3_config *config = dev->config;
	uintptr_t base = USB_EP_DIR_IS_IN(ep) ? config->uib : config->uibin;

	return base + SCK_BASE + FX3_SCK_STRIDE * USB_EP_GET_IDX(ep);
}

static void gctl_control_update(uint32_t clr, uint32_t set)
{
	unsigned int key = irq_lock();

	sys_write32((sys_read32(GCTL_CONTROL) & ~clr) | set, GCTL_CONTROL);
	irq_unlock(key);
}

/* Change the UIB clock sources: stop the clock, switch, restart. */
static void uib_clock_set(uint32_t pclk, uint32_t epmclk)
{
	uint32_t val = UIB_CLK_PCLK_SRC(pclk) | UIB_CLK_EPMCLK_SRC(epmclk);

	sys_write32(sys_read32(GCTL_UIB_CORE_CLK) & ~UIB_CLK_EN, GCTL_UIB_CORE_CLK);
	k_busy_wait(1);
	sys_write32(val, GCTL_UIB_CORE_CLK);
	sys_write32(val | UIB_CLK_EN, GCTL_UIB_CORE_CLK);
	k_busy_wait(1);
}

/* Stop an endpoint's socket and drop what is in it. */
static void udc_fx3_sck_reset(const struct device *dev, uint8_t ep)
{
	uintptr_t sck = sck_base(dev, ep);

	(void)fx3_dma_sck_disable(sck);
	sys_write32(FX3_SCK_INTR_ALL, sck + FX3_SCK_INTR);
	if (USB_EP_DIR_IS_IN(ep) || (USB_EP_GET_IDX(ep) != 0U)) {
		uint32_t off = USB_EP_DIR_IS_IN(ep) ? EEPM_ENDPOINT(USB_EP_GET_IDX(ep))
						    : IEPM_ENDPOINT(USB_EP_GET_IDX(ep));

		uib_set(dev, off, EPM_SOCKET_FLUSH);
		k_busy_wait(10);
		uib_clr(dev, off, EPM_SOCKET_FLUSH);
	}
}

/* Start one DMA buffer on EP0's socket. */
static int udc_fx3_sck_start(const struct device *dev, uint8_t ep, void *buf, size_t size,
			     size_t len)
{
	uint16_t dscr = ep0_dscr(dev, ep);
	uintptr_t sck = sck_base(dev, ep);
	uint8_t idx = USB_EP_GET_IDX(ep);
	bool in = USB_EP_DIR_IS_IN(ep);
	uint32_t bufsize = MAX(ROUND_UP(size, 16U), 16U);
	struct fx3_dma_dscr *d;

	if ((bufsize > FX3_DMA_BUFFER_MAX) || ((uintptr_t)buf % 16U != 0U)) {
		return -EINVAL;
	}

	if (in) {
		(void)sys_cache_data_flush_range(buf, size);
	} else {
		(void)sys_cache_data_invd_range(buf, bufsize);
	}

	if (fx3_dma_sck_disable(sck) != 0) {
		return -EBUSY;
	}
	sys_write32(FX3_SCK_STATUS_DEFAULT | FX3_SCK_STATUS_UNIT, sck + FX3_SCK_STATUS);
	sys_write32(FX3_SCK_INTR_ALL, sck + FX3_SCK_INTR);
	sys_write32(FX3_SCK_INTR_ERROR |
			    (in ? FX3_SCK_INTR_CONSUME_EVENT : FX3_SCK_INTR_PRODUCE_EVENT),
		    sck + FX3_SCK_INTR_MASK);
	sys_write32(dscr, sck + FX3_SCK_DSCR);
	sys_write32(1U, sck + FX3_SCK_SIZE); /* one buffer */
	sys_write32(0U, sck + FX3_SCK_COUNT);

	d = fx3_dma_dscr_get(dscr);
	d->buffer = (uint32_t)(uintptr_t)buf;
	if (in) {
		d->sync = FX3_DMA_SYNC_PROD(FX3_DMA_IP_CPU, 0U) | FX3_DMA_SYNC_EN_PROD_EVENT |
			  FX3_DMA_SYNC_EN_PROD_INT | FX3_DMA_SYNC_CONS(FX3_DMA_IP_UIB, idx) |
			  FX3_DMA_SYNC_EN_CONS_EVENT | FX3_DMA_SYNC_EN_CONS_INT;
		d->size =
			FIELD_PREP(FX3_DMA_SIZE_BYTE_COUNT, len) | bufsize | FX3_DMA_SIZE_OCCUPIED;
	} else {
		d->sync = FX3_DMA_SYNC_PROD(FX3_DMA_IP_UIBIN, idx) | FX3_DMA_SYNC_EN_PROD_EVENT |
			  FX3_DMA_SYNC_EN_PROD_INT | FX3_DMA_SYNC_CONS(FX3_DMA_IP_CPU, 0U) |
			  FX3_DMA_SYNC_EN_CONS_EVENT | FX3_DMA_SYNC_EN_CONS_INT;
		d->size = bufsize;
	}
	d->chain = FX3_DMA_CHAIN(FX3_DMA_DSCR_NONE, FX3_DMA_DSCR_NONE);
	fx3_dma_sync_for_device();

	sys_write32(sys_read32(sck + FX3_SCK_STATUS) | FX3_SCK_STATUS_GO_ENABLE,
		    sck + FX3_SCK_STATUS);
	return 0;
}

/*
 * Start a data endpoint's socket on an empty ring: descriptors not handed
 * over are empty for IN (the socket, the consumer, waits for a produce
 * event) and occupied for OUT (the socket, the producer, waits for a
 * consume event), as in the SoC's DMA driver.
 */
static void udc_fx3_ring_start(const struct device *dev, uint8_t ep)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	uintptr_t sck = sck_base(dev, ep);
	uint8_t idx = USB_EP_GET_IDX(ep);
	bool in = USB_EP_DIR_IS_IN(ep);

	udc_fx3_sck_reset(dev, ep);
	for (unsigned int i = 0; i < RING; i++) {
		struct fx3_dma_dscr *d = fx3_dma_dscr_get(r->dscr[i]);
		uint16_t next = r->dscr[(i + 1U) % RING];

		d->buffer = 0U;
		if (in) {
			d->sync = FX3_DMA_SYNC_PROD(FX3_DMA_IP_CPU, 0U) |
				  FX3_DMA_SYNC_CONS(FX3_DMA_IP_UIB, idx) |
				  FX3_DMA_SYNC_EN_CONS_INT | FX3_DMA_SYNC_EN_CONS_EVENT;
			d->size = 0U;
		} else {
			d->sync = FX3_DMA_SYNC_PROD(FX3_DMA_IP_UIBIN, idx) |
				  FX3_DMA_SYNC_CONS(FX3_DMA_IP_CPU, 0U) | FX3_DMA_SYNC_EN_PROD_INT |
				  FX3_DMA_SYNC_EN_PROD_EVENT;
			d->size = FX3_DMA_SIZE_OCCUPIED;
		}
		d->chain = FX3_DMA_CHAIN(next, next);
		r->buf[i] = NULL;
	}
	r->head = 0U;
	r->tail = 0U;
	r->count = 0U;
	r->sent = 0U;
	fx3_dma_sync_for_device();

	sys_write32(r->dscr[0], sck + FX3_SCK_DSCR);
	sys_write32(0U, sck + FX3_SCK_SIZE); /* no transfer limit */
	sys_write32(0U, sck + FX3_SCK_COUNT);
	sys_write32(FX3_SCK_INTR_ALL, sck + FX3_SCK_INTR);
	sys_write32(FX3_SCK_INTR_ERROR |
			    (in ? FX3_SCK_INTR_CONSUME_EVENT : FX3_SCK_INTR_PRODUCE_EVENT),
		    sck + FX3_SCK_INTR_MASK);
	sys_write32((FX3_SCK_STATUS_DEFAULT & ~FX3_SCK_STATUS_SUSP_TRANS) |
			    FX3_SCK_STATUS_GO_ENABLE,
		    sck + FX3_SCK_STATUS);
}

/* Stop a data socket and give its requests back, in order. */
static void udc_fx3_ring_cancel(const struct device *dev, uint8_t ep, int err)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	sys_snode_t *node;

	udc_fx3_sck_reset(dev, ep);
	while (r->count > 0U) {
		struct net_buf *buf = r->buf[r->tail];

		r->buf[r->tail] = NULL;
		r->tail = (r->tail + 1U) % RING;
		r->count--;
		if (buf != NULL) {
			udc_submit_ep_event(dev, buf, err);
		}
	}
	r->sent = 0U;
	while ((node = sys_slist_get(&r->pending)) != NULL) {
		udc_submit_ep_event(dev, CONTAINER_OF(node, struct net_buf, node), err);
	}
	udc_fx3_ep_busy_update(dev, r->owner);
}

/* Fill the next slot and hand it to the running socket. */
static void udc_fx3_ring_put(const struct device *dev, uint8_t ep, struct net_buf *buf,
			     uint8_t *data, size_t len)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	uint16_t n = r->dscr[r->head];
	struct fx3_dma_dscr *d = fx3_dma_dscr_get(n);
	uint32_t units = MAX(DIV_ROUND_UP(len, 16U), 1U);
	bool in = USB_EP_DIR_IS_IN(ep);

	d->buffer = (uint32_t)(uintptr_t)data;
	if (in) {
		d->size = FIELD_PREP(FX3_DMA_SIZE_BYTE_COUNT, len) |
			  FIELD_PREP(FX3_DMA_SIZE_BUFFER_SIZE, units) | FX3_DMA_SIZE_OCCUPIED;
	} else {
		d->size = FIELD_PREP(FX3_DMA_SIZE_BUFFER_SIZE, units);
	}
	r->buf[r->head] = buf;
	r->head = (r->head + 1U) % RING;
	r->count++;
	/* IN: the buffer is full (produce); OUT: it is free (consume). */
	fx3_dma_sck_event(sck_base(dev, ep), n, in);
}

/* The next request for a socket: from the endpoint, or from its stream */
static struct net_buf *udc_fx3_ring_next(struct udc_ep_config *cfg, struct udc_fx3_ring *r,
					 bool take)
{
	sys_snode_t *node;

	if (r->stream == 0U) {
		return take ? udc_buf_get(cfg) : udc_buf_peek(cfg);
	}

	node = take ? sys_slist_get(&r->pending) : sys_slist_peek_head(&r->pending);

	return (node != NULL) ? CONTAINER_OF(node, struct net_buf, node) : NULL;
}

/*
 * The most one slot of an IN endpoint may hold, 0 for no limit. A SuperSpeed
 * interrupt endpoint sends one burst in a service interval, and of a buffer
 * holding more the host gets nothing: it asks for the first packet again
 * (seen on the kit).
 */
static size_t udc_fx3_in_limit(const struct device *dev, const struct udc_ep_config *cfg)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (!priv->speed_ss ||
	    ((cfg->attributes & USB_EP_TRANSFER_TYPE_MASK) != USB_EP_TYPE_INTERRUPT)) {
		return 0U;
	}

	return udc_mps_ep_size(cfg) * (cfg->ss_burst + 1U);
}

/*
 * Write data that is about to be sent back to memory. A range operation loops
 * over every line of the range, so from the cache's size on cleaning the whole
 * cache is quicker, by far for large buffers.
 */
static void udc_fx3_clean(void *data, size_t len)
{
	if (len < DCACHE_BYTES) {
		(void)sys_cache_data_flush_range(data, len);
	} else {
		(void)sys_cache_data_flush_all();
	}
}

/*
 * One more slot of an IN request that is too long for a single one. The
 * request stays at the head of the queue until its last slot is filled.
 */
static void udc_fx3_ring_put_part(const struct device *dev, uint8_t ep, struct udc_ep_config *cfg,
				  struct net_buf *buf, size_t limit)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	size_t len = MIN(buf->len - r->sent, limit);
	/* Data after this slot, or a ZLP */
	bool more = ((r->sent + len) < buf->len) || ((len != 0U) && udc_ep_buf_has_zlp(buf));
	uint8_t *data = (len != 0U) ? buf->data + r->sent : buf->data;

	udc_fx3_clean(data, len);
	if (more) {
		udc_fx3_ring_put(dev, ep, NULL, data, len);
		r->sent += len;
	} else {
		udc_ep_buf_clear_zlp(buf);
		(void)udc_buf_get(cfg);
		udc_fx3_ring_put(dev, ep, buf, data, len);
		r->sent = 0U;
	}
}

/* Hand queued requests to a data socket's ring while there is room. */
static void udc_fx3_ring_fill(const struct device *dev, uint8_t ep)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, r->owner);
	bool in = USB_EP_DIR_IS_IN(ep);
	struct net_buf *buf;

	if ((cfg == NULL) || !cfg->stat.enabled || cfg->stat.halted) {
		return;
	}

	while ((r->count < RING) && ((buf = udc_fx3_ring_next(cfg, r, false)) != NULL)) {
		/* An IN request ending in a ZLP takes a second slot for it. */
		bool zlp = in && udc_ep_buf_has_zlp(buf) && (buf->len != 0U);
		size_t size = in ? buf->len : ROUND_UP(MAX(buf->size, 1U), 16U);
		size_t limit = in ? udc_fx3_in_limit(dev, cfg) : 0U;

		/* Each slot's data has to start 16-byte aligned. */
		if ((limit != 0U) && (size > limit) && ((limit % 16U) == 0U) &&
		    ((uintptr_t)buf->data % 16U == 0U)) {
			udc_fx3_ring_put_part(dev, ep, cfg, buf, limit);
			continue;
		}
		if (zlp && ((r->count + 2U) > RING)) {
			break;
		}
		buf = udc_fx3_ring_next(cfg, r, true);
		if ((size > FX3_DMA_BUFFER_MAX) || ((uintptr_t)buf->data % 16U != 0U) ||
		    ((limit != 0U) && (size > limit))) {
			udc_submit_ep_event(dev, buf, -EINVAL);
			continue;
		}
		if (in) {
			udc_fx3_clean(buf->data, buf->len);
			if (zlp) {
				udc_ep_buf_clear_zlp(buf);
				udc_fx3_ring_put(dev, ep, NULL, buf->data, buf->len);
				udc_fx3_ring_put(dev, ep, buf, buf->data, 0U);
			} else {
				udc_fx3_ring_put(dev, ep, buf, buf->data, buf->len);
			}
		} else {
			(void)sys_cache_data_invd_range(buf->data, size);
			udc_fx3_ring_put(dev, ep, buf, buf->data, size);
		}
	}
	udc_fx3_ep_busy_update(dev, r->owner);
}

/*
 * Fill an endpoint's rings: on a stream endpoint, first sort the queued
 * requests onto the rings of their streams.
 */
static void udc_fx3_ep_fill(const struct device *dev, uint8_t ep)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, ep);
	uint8_t scks[NUM_STREAMS];
	struct net_buf *buf;
	size_t n;

	if ((cfg == NULL) || !cfg->stat.enabled) {
		return;
	}

	n = ep_scks(dev, cfg, scks);
	if (cfg->ss_streams != 0U) {
		while ((buf = udc_buf_get(cfg)) != NULL) {
			uint16_t stream = udc_get_buf_info(buf)->stream_id;

			sys_slist_append(&ep_ring(dev, stream_sck(dev, ep, stream))->pending,
					 &buf->node);
		}
	}
	for (size_t i = 0; i < n; i++) {
		udc_fx3_ring_fill(dev, scks[i]);
	}
}

/* Complete, in order, the slots the socket has finished with. */
static void udc_fx3_ring_retire(const struct device *dev, uint8_t ep)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	bool in = USB_EP_DIR_IS_IN(ep);

	while (r->count > 0U) {
		uint32_t size = fx3_dma_dscr_size(r->dscr[r->tail]);
		struct net_buf *buf = r->buf[r->tail];

		/* Written back empty after IN, occupied after OUT. */
		if (((size & FX3_DMA_SIZE_OCCUPIED) != 0U) == in) {
			break;
		}
		r->buf[r->tail] = NULL;
		r->tail = (r->tail + 1U) % RING;
		r->count--;
		if (buf == NULL) {
			continue;
		}
		if (!in) {
			size_t len = MIN(FIELD_GET(FX3_DMA_SIZE_BYTE_COUNT, size),
					 net_buf_tailroom(buf));

			/* Lines the CPU may have read meanwhile hold stale data. */
			(void)sys_cache_data_invd_range(buf->data, buf->size);
			net_buf_add(buf, len);
		}
		udc_submit_ep_event(dev, buf, 0);
	}
	udc_fx3_ep_busy_update(dev, r->owner);
}

/* Let the controller go on with the data or status stage. */
static void udc_fx3_ep0_ack(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (!priv->setup_acked) {
		priv->setup_acked = true;
		if (priv->speed_ss) {
			uib_set(dev, PROT_CS, PROT_CS_SETUP_CLR_BUSY);
		} else {
			uib_set(dev, DEV_CS, DEV_CS_SETUP_CLR_BUSY);
		}
	}
}

static void udc_fx3_ep0_enable_hw(const struct device *dev)
{
	uib_set(dev, IEPM_CS, IEPM_EPM_FLUSH | IEPM_EPM_MUX_RESET);
	k_busy_wait(1);
	uib_clr(dev, IEPM_CS, IEPM_EPM_FLUSH | IEPM_EPM_MUX_RESET);
	k_busy_wait(1);
	uib_wr(dev, EEPM_ENDPOINT(0), EP0_MPS);
	uib_wr(dev, IEPM_ENDPOINT(0), EP0_MPS);
	uib_wr(dev, DEV_EPI_CS(0),
	       (uib_rd(dev, DEV_EPI_CS(0)) & ~(EP_PAYLOAD | EP_STALL)) | EP_VALID | EP0_MPS);
	uib_wr(dev, DEV_EPO_CS(0),
	       (uib_rd(dev, DEV_EPO_CS(0)) & ~(EP_PAYLOAD | EP_STALL)) | EP_VALID | EP0_MPS);
}

/*
 * EP0 at SuperSpeed, at connect and after each reset (TRM 6.9.4; the
 * boot firmware's order): type control in the protocol layer (the reset
 * value 0x40 is isochronous), stall cleared, the endpoint memory on,
 * EP0 valid with 512 bytes.
 */
static void udc_fx3_ss_ep0_enable(const struct device *dev)
{
	uib_wr(dev, PROT_EPI_CS2(0), SSEP_CS2_EP0);
	uib_wr(dev, PROT_EPO_CS2(0), SSEP_CS2_EP0);
	uib_clr(dev, PROT_EPO_CS1(0), SSEP_STALL);
	uib_clr(dev, PROT_EPI_CS1(0), SSEP_STALL);
	uib_set(dev, OTG_CTRL, OTG_SSEPM_ENABLE);
	uib_set(dev, IEPM_CS, IEPM_EPM_FLUSH | IEPM_EPM_MUX_RESET);
	k_busy_wait(1);
	uib_clr(dev, IEPM_CS, IEPM_EPM_FLUSH | IEPM_EPM_MUX_RESET);
	k_busy_wait(1);
	uib_set(dev, PROT_EPI_CS1(0), SSEP_VALID);
	uib_wr(dev, EEPM_ENDPOINT(0), EP0_SS_MPS);
	uib_set(dev, PROT_EPO_CS1(0), SSEP_VALID);
	uib_wr(dev, IEPM_ENDPOINT(0), EP0_SS_MPS);
}

/* Status IN stage: releasing the controller completes it. */
static void udc_fx3_ep0_status_in(const struct device *dev, struct udc_ep_config *cfg)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	struct net_buf *buf;

	if (priv->fake_status) {
		/* The SET_ADDRESS the controller did itself: nothing to do. */
		priv->fake_status = false;
		if (priv->setup_deferred) {
			priv->setup_deferred = false;
			k_event_post(&priv->events, EVT_SETUP);
		}
	} else {
		udc_fx3_ep0_ack(dev);
	}
	buf = udc_buf_get(cfg);
	udc_submit_ep_event(dev, buf, 0);
}

/* Start EP0's next queued request, if it is idle. */
static void udc_fx3_xfer_start(const struct device *dev, uint8_t ep)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, ep);
	struct net_buf *buf;
	struct udc_buf_info *bi;
	int err;

	if ((cfg == NULL) || udc_ep_is_busy(cfg) || cfg->stat.halted) {
		return;
	}
	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		return;
	}
	bi = udc_get_buf_info(buf);

	if (ep == USB_CONTROL_EP_OUT) {
		if (bi->setup) {
			return; /* waits for the next SETUP packet */
		}
		udc_fx3_ep0_ack(dev);
	} else if (ep == USB_CONTROL_EP_IN) {
		if (bi->status) {
			udc_fx3_ep0_status_in(dev, cfg);
			return;
		}
		udc_fx3_ep0_ack(dev);
	}

	if (USB_EP_DIR_IS_IN(ep)) {
		err = udc_fx3_sck_start(dev, ep, buf->data, buf->len, buf->len);
	} else {
		err = udc_fx3_sck_start(dev, ep, buf->data, buf->size, 0U);
	}
	if (err != 0) {
		buf = udc_buf_get(cfg);
		udc_submit_ep_event(dev, buf, err);
		return;
	}
	udc_ep_set_busy(cfg, true);
}

/* EP0 only: the data endpoints use their rings. */
static void udc_fx3_done(const struct device *dev, uint8_t ep, int err)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, ep);
	struct net_buf *buf;

	if (!udc_ep_is_busy(cfg)) {
		return; /* cancelled by a new SETUP or a reset */
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		udc_ep_set_busy(cfg, false);
		return;
	}

	if ((err == 0) && USB_EP_DIR_IS_IN(ep) && udc_ep_buf_has_zlp(buf)) {
		udc_ep_buf_clear_zlp(buf);
		err = udc_fx3_sck_start(dev, ep, buf->data, 0U, 0U);
		if (err == 0) {
			return;
		}
	}

	buf = udc_buf_get(cfg);
	udc_ep_set_busy(cfg, false);
	if ((err == 0) && USB_EP_DIR_IS_OUT(ep)) {
		uint32_t size = fx3_dma_dscr_size(ep0_dscr(dev, ep));
		size_t len = MIN(FIELD_GET(FX3_DMA_SIZE_BYTE_COUNT, size), net_buf_tailroom(buf));

		(void)sys_cache_data_invd_range(buf->data, buf->size);
		net_buf_add(buf, len);
	}
	udc_submit_ep_event(dev, buf, err);
}

static void udc_fx3_handle_setup(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint8_t addr = priv->speed_ss ? FIELD_GET(PROT_CS_ADDR, uib_rd(dev, PROT_CS))
				      : FIELD_GET(DEV_CS_ADDR, uib_rd(dev, DEV_CS));
	struct usb_setup_packet setup;
	unsigned int key;

	if ((addr != priv->addr) && (addr != 0U)) {
		/* The controller did a SET_ADDRESS: tell the stack first. */
		struct usb_setup_packet set_addr = {
			.bmRequestType = 0x00,
			.bRequest = USB_SREQ_SET_ADDRESS,
			.wValue = sys_cpu_to_le16(addr),
		};

		priv->addr = addr;
		priv->fake_status = true;
		priv->setup_deferred = true;
		LOG_DBG("address %u", addr);
		udc_setup_received(dev, &set_addr);
		return;
	}
	if (priv->setup_deferred) {
		return; /* still waiting for that status stage */
	}

	key = irq_lock();
	memcpy(&setup, priv->setup, sizeof(setup));
	irq_unlock(key);

	udc_fx3_sck_reset(dev, USB_CONTROL_EP_IN);
	udc_fx3_sck_reset(dev, USB_CONTROL_EP_OUT);
	if (USB_REQTYPE_GET_DIR(setup.bmRequestType) == USB_REQTYPE_DIR_TO_HOST) {
		uib_wr(dev, DEV_EPI_XFER_CNT(0), sys_le16_to_cpu(setup.wLength));
	} else {
		uib_wr(dev, DEV_EPO_XFER_CNT(0), sys_le16_to_cpu(setup.wLength));
	}
	priv->setup_acked = false;

	LOG_DBG("setup %02x %02x %04x %04x %04x", setup.bmRequestType, setup.bRequest,
		sys_le16_to_cpu(setup.wValue), sys_le16_to_cpu(setup.wIndex),
		sys_le16_to_cpu(setup.wLength));
	udc_setup_received(dev, &setup);
}

static void udc_fx3_report_reset(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (priv->reset_pending) {
		priv->reset_pending = false;
		udc_submit_event(dev, UDC_EVT_RESET, 0);
	}
}

static void udc_fx3_handle_reset(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	/*
	 * A bus reset also ends a suspend, and the controller reports no
	 * resume then; the stack's reset handling clears its own state.
	 */
	if (udc_is_suspended(dev)) {
		udc_set_suspended(dev, false);
	}

	udc_fx3_sck_reset(dev, USB_CONTROL_EP_IN);
	udc_fx3_sck_reset(dev, USB_CONTROL_EP_OUT);
	if (priv->speed_ss) {
		udc_fx3_ss_ep0_enable(dev);
	} else {
		udc_fx3_ep0_enable_hw(dev);
	}
	priv->addr = 0U;
	priv->speed_hs = false;
	priv->fake_status = false;
	priv->setup_deferred = false;
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_IN), false);
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT), false);

	/*
	 * The stack picks its descriptors by the speed it reads at the reset
	 * event, and HSGRANT comes after URESET: report the reset at HSGRANT,
	 * or at the first SETUP packet when the host stays at full speed.
	 * At SuperSpeed the speed is known at the link reset: report it now,
	 * before the next request is queued (the stack handles queued
	 * transfers ahead of a reset still waiting in its message queue).
	 */
	priv->reset_pending = true;
	if (priv->speed_ss) {
		udc_fx3_report_reset(dev);
	}
}

static void udc_fx3_fallback(const struct device *dev);
static void udc_fx3_back_to_ss(const struct device *dev);
static void udc_fx3_ss_enable(const struct device *dev);

static void udc_fx3_thread(void *arg1, void *arg2, void *arg3)
{
	const struct device *dev = arg1;
	const struct udc_fx3_config *config = dev->config;
	struct udc_fx3_data *priv = udc_get_private(dev);

	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (true) {
		uint32_t evt = k_event_wait_safe(&priv->events, EVT_ALL, false, K_FOREVER);

		udc_lock_internal(dev, K_FOREVER);
		if ((evt & EVT_VBUS) != 0U) {
			bool vbus = (sys_read32(GCTL_IOPOWER) & GCTL_IOPOWER_VBUS) != 0U;

			if (vbus != priv->vbus) {
				priv->vbus = vbus;
				udc_submit_event(
					dev, vbus ? UDC_EVT_VBUS_READY : UDC_EVT_VBUS_REMOVED, 0);
			}
			/*
			 * Fell back to USB 2.0 and the cable is gone: the next
			 * host may be a USB 3.0 one, so start over with USB 3.0.
			 * Untested: the CYUSB3KIT-003 is powered from VBUS, so
			 * there it never runs.
			 */
			if (!vbus && config->ss && udc_is_enabled(dev) &&
			    ((uib_rd(dev, OTG_CTRL) & OTG_SSDEV_ENABLE) == 0U)) {
				udc_fx3_back_to_ss(dev);
			}
		}
		/*
		 * Suspend first: when both come in one go, the bus went idle
		 * (before the host's first reset, or between its retries) and
		 * then the reset ended the suspend.
		 */
		if (((evt & EVT_SUSPEND) != 0U) && !udc_is_suspended(dev)) {
			udc_set_suspended(dev, true);
			udc_submit_event(dev, UDC_EVT_SUSPEND, 0);
		}
		if (((evt & EVT_RESUME) != 0U) && udc_is_suspended(dev)) {
			udc_set_suspended(dev, false);
			udc_submit_event(dev, UDC_EVT_RESUME, 0);
		}
		if ((evt & EVT_SS_LINK) != 0U) {
			udc_submit_event(dev, UDC_EVT_SS_LINK_STATE, priv->ss_link);
		}
		if (((evt & EVT_FALLBACK) != 0U) &&
		    ((uib_rd(dev, OTG_CTRL) & OTG_SSDEV_ENABLE) != 0U)) {
			udc_fx3_fallback(dev);
		}
		if (((evt & EVT_RESET) != 0U) && priv->ss_retry &&
		    ((uib_rd(dev, OTG_CTRL) & OTG_SSDEV_ENABLE) == 0U)) {
			priv->ss_retry = false;
			udc_fx3_ss_enable(dev);
		}
		if ((evt & EVT_RESET) != 0U) {
			udc_fx3_handle_reset(dev);
		}
		if ((evt & EVT_HSGRANT) != 0U) {
			priv->speed_hs = (uib_rd(dev, DEV_PWR_CS) & DEV_PWR_HSM) != 0U;
			udc_fx3_report_reset(dev);
		}
		if ((evt & EVT_SETUP) != 0U) {
			/*
			 * Talking USB 2.0 after a USB 3.0 failure: try USB 3.0
			 * again at the next bus reset, up to UDC_FX3_SS_TRIES
			 * failures in a row (the boot firmware allows 5).
			 */
			if (config->ss && (priv->ss_fails > 0U) &&
			    (priv->ss_fails < UDC_FX3_SS_TRIES) &&
			    ((uib_rd(dev, OTG_CTRL) & OTG_SSDEV_ENABLE) == 0U)) {
				priv->ss_retry = true;
			}
			udc_fx3_report_reset(dev);
			udc_fx3_handle_setup(dev);
		}
		if ((evt & EVT_EP) != 0U) {
			uint32_t err = (uint32_t)atomic_clear(&priv->ep_err);
			uint32_t done = (uint32_t)atomic_clear(&priv->ep_done) | err;
			uint32_t start = done | (uint32_t)atomic_clear(&priv->ep_queued);

			for (uint32_t m = done; m != 0U; m &= m - 1U) {
				unsigned int bit = find_lsb_set(m) - 1U;
				uint8_t ep = bit_ep(bit);
				bool failed = (err & BIT(bit)) != 0U;

				if (USB_EP_GET_IDX(ep) == 0U) {
					udc_fx3_done(dev, ep, failed ? -EIO : 0);
				} else if (failed) {
					udc_fx3_ring_retire(dev, ep);
					udc_fx3_ring_cancel(dev, ep, -EIO);
					udc_fx3_ring_start(dev, ep);
				} else {
					udc_fx3_ring_retire(dev, ep);
				}
			}
			for (uint32_t m = start; m != 0U; m &= m - 1U) {
				uint8_t ep = bit_ep(find_lsb_set(m) - 1U);

				if (USB_EP_GET_IDX(ep) == 0U) {
					udc_fx3_xfer_start(dev, ep);
				} else {
					udc_fx3_ep_fill(dev, ep_ring(dev, ep)->owner);
				}
			}
		}
		if ((evt & EVT_SETUP) != 0U) {
			udc_fx3_xfer_start(dev, USB_CONTROL_EP_IN);
			udc_fx3_xfer_start(dev, USB_CONTROL_EP_OUT);
		}
		udc_unlock_internal(dev);
	}
}

/*
 * One write through the USB 3.0 PHY's register port (not in the TRM: the
 * SDK library's CyFx3UsbWritePhyReg, from its disassembly): address, then
 * data, each latched with a strobe the PHY acknowledges, then a write
 * strobe. The PHY only answers while SSDEV_ENABLE is set.
 */
static int udc_fx3_ss_cr_strobe(const struct device *dev, uint32_t word, uint32_t strobe)
{
	bool ack = true;

	uib_wr(dev, LNK_PHY_CR_CTRL, word | strobe);
	for (int t = 0; (uib_rd(dev, LNK_PHY_CR_STATUS) & CR_ACK) == 0U; t++) {
		if (t == 100) {
			return -ETIMEDOUT;
		}
		k_busy_wait(1);
	}
	uib_wr(dev, LNK_PHY_CR_CTRL, word);
	for (int t = 0; ack; t++) {
		ack = (uib_rd(dev, LNK_PHY_CR_STATUS) & CR_ACK) != 0U;
		if (ack && (t == 100)) {
			return -ETIMEDOUT;
		}
		k_busy_wait(1);
	}

	return 0;
}

static int udc_fx3_ss_phy_write(const struct device *dev, uint16_t addr, uint16_t val)
{
	int err;

	if ((uib_rd(dev, OTG_CTRL) & OTG_SSDEV_ENABLE) == 0U) {
		return -EAGAIN;
	}
	uib_wr(dev, LNK_PHY_CR_CTRL, addr);
	err = udc_fx3_ss_cr_strobe(dev, addr, CR_CAP_ADDR);
	if (err == 0) {
		uib_wr(dev, LNK_PHY_CR_CTRL, val);
		err = udc_fx3_ss_cr_strobe(dev, val, CR_CAP_DATA);
	}
	if (err == 0) {
		err = udc_fx3_ss_cr_strobe(dev, val, CR_WRITE);
	}

	return err;
}

/*
 * USB 3.0 link interrupts. At connect the boot firmware sets the TX trim
 * and writes the PHY (see the top), then EP0 is set up; a warm or hot
 * reset sets EP0 up again and is a bus reset for the stack.
 */
/* LNK_DEVICE_POWER_CONTROL's answer to the host's U1 and U2 requests */
static uint32_t udc_fx3_ux_policy(const struct udc_fx3_data *priv)
{
	/* AUTO, ACCEPT, REJECT: AUTO rejects too (see the top). */
	static const uint32_t u1[] = {PWR_NO_U1, PWR_YES_U1, PWR_NO_U1};
	static const uint32_t u2[] = {PWR_NO_U2, PWR_YES_U2, PWR_NO_U2};

	if (priv->force_pm_accept) {
		return PWR_YES_U1 | PWR_YES_U2;
	}

	return u1[priv->u1_policy] | u2[priv->u2_policy];
}

static uint32_t udc_fx3_lnk_isr(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint32_t li = uib_rd(dev, LNK_INTR) & uib_rd(dev, LNK_INTR_MASK);
	uint32_t evt = 0U;

	uib_wr(dev, LNK_INTR, li);

	if ((li & LNK_STATE_CHG) != 0U) {
		uint8_t st = FIELD_GET(LTSSM_STATE, uib_rd(dev, LNK_LTSSM_STATE));

		/*
		 * Link training starts the LMP exchange over (the boot
		 * firmware restarts its timers on entering Polling.LFPS or
		 * Polling.RxEq).
		 */
		if (((st == LTSSM_POLLING_LFPS) || (st == LTSSM_POLLING_RXEQ)) &&
		    (st != priv->ltssm)) {
			uib_wr(dev, PROT_LMP_PORT_CAP_TIMER, LMP_TIMER_18_5US);
			uib_wr(dev, PROT_LMP_PORT_CFG_TIMER, LMP_TIMER_18_5US | LMP_TX_DISABLE);
			priv->lmp_cap = false;
			priv->lmp_cfg = false;
		}
		/*
		 * In U3 the USB 3.0 PHY's RX_VALID is forced off, and let go
		 * when the link leaves U3 (PHY register 0x1005, from the SDK).
		 * Without this, a wake that the host started stayed in
		 * Recovery.Active for its 12 ms and ended in SS.Inactive.
		 */
		if (st == LTSSM_U3) {
			priv->rx_valid_off = true;
			(void)udc_fx3_ss_phy_write(dev, 0x1005, 0x0020);
		} else if (priv->rx_valid_off) {
			priv->rx_valid_off = false;
			(void)udc_fx3_ss_phy_write(dev, 0x1005, 0x0000);
		}
		/*
		 * U3 is suspend; back in U0 (through Recovery) is resume, as
		 * the boot firmware reports them.
		 */
		if (st == LTSSM_U3) {
			priv->ss_suspended = true;
			evt |= EVT_SUSPEND;
		} else if ((st == LTSSM_U0) && priv->ss_suspended) {
			priv->ss_suspended = false;
			evt |= EVT_RESUME;
		}
		if ((st == LTSSM_U1) || (st == LTSSM_U2)) {
			priv->ss_link = (st == LTSSM_U1) ? UDC_SS_LINK_U1 : UDC_SS_LINK_U2;
			evt |= EVT_SS_LINK;
		} else if ((st == LTSSM_U0) && (priv->ss_link != UDC_SS_LINK_U0)) {
			priv->ss_link = UDC_SS_LINK_U0;
			evt |= EVT_SS_LINK;
		}
		priv->ltssm = st;
	}
	if ((li & LNK_LGO_U3) != 0U) {
		/* Always accept suspend (boot firmware). */
		uib_set(dev, LNK_DEVICE_POWER_CONTROL, PWR_TX_LAU);
	}
	if ((li & LNK_CONNECT) != 0U) {
		if ((uib_rd(dev, OTG_CTRL) & OTG_DEV_ENABLE) != 0U) {
			/* A retry got through: USB 2.0 off (boot firmware). */
			uib_set(dev, DEV_PWR_CS, DEV_PWR_DISCON);
			uib_clr(dev, OTG_CTRL, OTG_DEV_ENABLE);
			uib_wr(dev, DEV_CTL_INTR, UINT32_MAX);
			uib_clr(dev, UIB_INTR_MASK, UIB_INTR_DEV_CTL);
			uib_clock_set(UIB_CLK_SRC_USB3_PHY, UIB_CLK_SRC_USB3_PHY);
		}
		priv->ss_fails = 0U;
		uib_wr(dev, LNK_PHY_TX_TRIM, TX_TRIM_SDK);
		(void)udc_fx3_ss_phy_write(dev, 0x1006, 0x0180);
		(void)udc_fx3_ss_phy_write(dev, 0x1024, 0x0080);
		(void)udc_fx3_ss_phy_write(dev, 0x0030, 0x00C0);
		(void)udc_fx3_ss_phy_write(dev, 0x1010, 0x0080);
		udc_fx3_ss_ep0_enable(dev);
		priv->speed_ss = true;
	}
	if ((li & LNK_RESET) != 0U) {
		udc_fx3_ss_ep0_enable(dev);
		evt |= EVT_RESET;
	}
	if ((li & LNK_DISCONNECT) != 0U) {
		priv->speed_ss = false;
		/*
		 * The link gave up (no USB 3.0 receiver, or training failed).
		 * With VBUS still there the host is a USB 2.0 one: go on at
		 * USB 2.0, as the boot firmware does.
		 */
		if ((sys_read32(GCTL_IOPOWER) & GCTL_IOPOWER_VBUS) != 0U) {
			evt |= EVT_FALLBACK;
		}
	}

	return evt;
}

/*
 * USB 3.0 protocol interrupts: the LMP exchange after link training
 * (boot firmware: answer the host's Port Configuration with our
 * response, then stop both timers), and SETUP packets.
 */
static uint32_t udc_fx3_prot_isr(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint32_t pi = uib_rd(dev, PROT_INTR) & uib_rd(dev, PROT_INTR_MASK);
	uint32_t evt = 0U;

	uib_wr(dev, PROT_INTR, pi);

	if ((pi & PROT_LMP_RCV) != 0U) {
		bool force = (uib_rd(dev, PROT_LMP_RECEIVED) & LMP_FORCE_LINKPM_ACCEPT) != 0U;

		if (force != priv->force_pm_accept) {
			priv->force_pm_accept = force;
			uib_wr(dev, LNK_DEVICE_POWER_CONTROL, udc_fx3_ux_policy(priv));
		}
	}
	if ((pi & PROT_LMP_PORT_CAP) != 0U) {
		uib_wr(dev, PROT_LMP_PORT_CAP_TIMER, LMP_TX_DISABLE | LMP_RX_DISABLE);
		priv->lmp_cap = true;
	}
	if ((pi & PROT_LMP_PORT_CFG) != 0U) {
		if (priv->lmp_cap && !priv->lmp_cfg) {
			uib_set(dev, PROT_LMP_PORT_CFG_TX, LMP_SEND);
			priv->lmp_cfg = true;
		}
		uib_wr(dev, PROT_LMP_PORT_CFG_TIMER, LMP_TX_DISABLE | LMP_RX_DISABLE);
	}
	if ((pi & (PROT_TIMEOUT_PORT_CAP | PROT_TIMEOUT_PORT_CFG)) != 0U) {
		/* The host did not finish the LMP exchange (boot firmware). */
		evt |= EVT_FALLBACK;
	}
	/* The SuperSpeed counterpart of SOF, every 125 us. */
	if (IS_ENABLED(CONFIG_UDC_ENABLE_SOF) && ((pi & PROT_ITP) != 0U)) {
		udc_submit_sof_event(dev);
	}
	if ((pi & PROT_SUTOK) != 0U) {
		/* A new SETUP clears the protocol stall of the last one. */
		uib_clr(dev, PROT_EPI_CS1(0), SSEP_STALL);
		uib_clr(dev, PROT_EPO_CS1(0), SSEP_STALL);
		priv->setup[0] = uib_rd(dev, PROT_SETUPDAT0);
		priv->setup[1] = uib_rd(dev, PROT_SETUPDAT1);
		evt |= EVT_SETUP;
	}

	return evt;
}

static void udc_fx3_core_isr(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint32_t uib = uib_rd(dev, UIB_INTR) & uib_rd(dev, UIB_INTR_MASK);
	uint32_t ctl = uib_rd(dev, DEV_CTL_INTR) & uib_rd(dev, DEV_CTL_INTR_MASK);
	uint32_t evt = 0U;

	uib_wr(dev, DEV_CTL_INTR, ctl);

	if ((uib & UIB_INTR_LNK) != 0U) {
		evt |= udc_fx3_lnk_isr(dev);
	}
	if ((uib & UIB_INTR_PROT) != 0U) {
		evt |= udc_fx3_prot_isr(dev);
	}

	/* Every (micro)frame, so straight from here like udc_dwc2. */
	if (IS_ENABLED(CONFIG_UDC_ENABLE_SOF) && ((ctl & CTL_SOF) != 0U)) {
		udc_submit_sof_event(dev);
	}

	if ((ctl & CTL_SUDAV) != 0U) {
		/* A new SETUP clears the protocol stall of the last one. */
		uib_clr(dev, DEV_EPI_CS(0), EP_STALL);
		uib_clr(dev, DEV_EPO_CS(0), EP_STALL);
		priv->setup[0] = uib_rd(dev, DEV_SETUPDAT0);
		priv->setup[1] = uib_rd(dev, DEV_SETUPDAT1);
		evt |= EVT_SETUP;
	}
	evt |= ((ctl & CTL_URESET) != 0U) ? EVT_RESET : 0U;
	evt |= ((ctl & CTL_HSGRANT) != 0U) ? EVT_HSGRANT : 0U;
	evt |= ((ctl & CTL_SUSP) != 0U) ? EVT_SUSPEND : 0U;
	evt |= ((ctl & CTL_URESUME) != 0U) ? EVT_RESUME : 0U;

	if (evt != 0U) {
		k_event_post(&priv->events, evt);
	}
}

static void udc_fx3_power_isr(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if ((sys_read32(GCTL_IOPOWER_INTR) & GCTL_IOPOWER_VBUS) != 0U) {
		sys_write32(GCTL_IOPOWER_VBUS, GCTL_IOPOWER_INTR);
		k_event_post(&priv->events, EVT_VBUS);
	}
}

/* Socket interrupts of one adapter: bit n of its global SCK_INTR is socket n. */
static uint32_t udc_fx3_dma_adapter(uintptr_t base, uint32_t done_evt, uint32_t *err,
				    unsigned int shift)
{
	uint32_t pending = sys_read32(base + SCK_GLOBAL_INTR) & GENMASK(NUM_EPS_MAX - 1U, 0);
	uint32_t done = 0U;

	for (uint32_t m = pending; m != 0U; m &= m - 1U) {
		unsigned int n = find_lsb_set(m) - 1U;
		uintptr_t sck = base + SCK_BASE + FX3_SCK_STRIDE * n;
		uint32_t intr =
			sys_read32(sck + FX3_SCK_INTR) & sys_read32(sck + FX3_SCK_INTR_MASK);

		sys_write32(intr, sck + FX3_SCK_INTR);
		if ((intr & FX3_SCK_INTR_ERROR) != 0U) {
			*err |= BIT(shift + n);
		} else if ((intr & done_evt) != 0U) {
			done |= BIT(shift + n);
		}
	}

	return done;
}

static void udc_fx3_dma_isr(const struct device *dev)
{
	const struct udc_fx3_config *config = dev->config;
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint32_t err = 0U;
	uint32_t done;

	done = udc_fx3_dma_adapter(config->uib, FX3_SCK_INTR_CONSUME_EVENT, &err, 16U);
	done |= udc_fx3_dma_adapter(config->uibin, FX3_SCK_INTR_PRODUCE_EVENT, &err, 0U);

	if ((done | err) != 0U) {
		atomic_or(&priv->ep_done, (atomic_val_t)done);
		atomic_or(&priv->ep_err, (atomic_val_t)err);
		k_event_post(&priv->events, EVT_EP);
	}
}

static int udc_fx3_ep_enqueue(const struct device *dev, struct udc_ep_config *const cfg,
			      struct net_buf *buf)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	udc_buf_put(cfg, buf);
	atomic_or(&priv->ep_queued, (atomic_val_t)ep_bit(cfg->addr));
	k_event_post(&priv->events, EVT_EP);

	return 0;
}

static int udc_fx3_ep_dequeue(const struct device *dev, struct udc_ep_config *const cfg)
{
	unsigned int key;

	if (USB_EP_GET_IDX(cfg->addr) != 0U) {
		uint8_t scks[NUM_STREAMS];
		size_t n = ep_scks(dev, cfg, scks);

		for (size_t i = 0; i < n; i++) {
			udc_fx3_ring_cancel(dev, scks[i], -ECONNABORTED);
		}
		udc_ep_cancel_queued(dev, cfg);
		for (size_t i = 0; i < n; i++) {
			udc_fx3_ring_start(dev, scks[i]);
		}
		return 0;
	}

	key = irq_lock();
	udc_fx3_sck_reset(dev, cfg->addr);
	udc_ep_cancel_queued(dev, cfg);
	udc_ep_set_busy(cfg, false);
	irq_unlock(key);

	return 0;
}

/* Reset an endpoint's data toggle to DATA0 (TRM 10.11.5). */
static void udc_fx3_toggle_reset(const struct device *dev, uint8_t ep)
{
	uint32_t sel =
		FIELD_PREP(TOGGLE_EP, USB_EP_GET_IDX(ep)) | (USB_EP_DIR_IS_IN(ep) ? TOGGLE_IO : 0U);
	uint32_t val = sel;

	for (int i = 0; i < 2; i++, val |= TOGGLE_R) {
		/* Writing TOGGLE_VALID as 0 clears it and starts the step. */
		uib_wr(dev, DEV_TOGGLE, val);
		for (int t = 0; (uib_rd(dev, DEV_TOGGLE) & TOGGLE_VALID) == 0U; t++) {
			if (t == 100) {
				LOG_ERR("ep 0x%02x toggle reset timeout", ep);
				return;
			}
			k_busy_wait(1);
		}
	}
}

static inline uint32_t prot_ep_cs1(uint8_t ep)
{
	return USB_EP_DIR_IS_IN(ep) ? PROT_EPI_CS1(USB_EP_GET_IDX(ep))
				    : PROT_EPO_CS1(USB_EP_GET_IDX(ep));
}

/* PROT_EPI/EPO_CS1 of an enabled SuperSpeed endpoint */
static inline uint32_t ssep_cs1(const struct udc_ep_config *cfg)
{
	return SSEP_VALID |
	       ((cfg->ss_streams != 0U) ? (SSEP_STREAM_EN | SSEP_STREAM_ERR_STALL) : 0U);
}

static inline uint32_t mapped_stream(uint8_t sck)
{
	return USB_EP_DIR_IS_IN(sck) ? PROT_EPI_MAPPED_STREAM(USB_EP_GET_IDX(sck))
				     : PROT_EPO_MAPPED_STREAM(USB_EP_GET_IDX(sck));
}

/*
 * Map each stream of an endpoint to its socket (TRM 10.16.14; the SDK's
 * CyU3PUsbMapStream), with the socket's packet size in the EPM and its ring
 * running. Stream 1 is on the endpoint's own socket, which the caller sets
 * up.
 */
static int udc_fx3_streams_map(const struct device *dev, struct udc_ep_config *const cfg)
{
	uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	uint16_t mps = udc_mps_ep_size(cfg);
	uint8_t scks[NUM_STREAMS];
	size_t n = ep_scks(dev, cfg, scks);

	for (size_t i = 1; i < n; i++) {
		if (ep_ring(dev, scks[i])->owner != scks[i]) {
			LOG_ERR("ep 0x%02x: stream sockets in use", cfg->addr);
			return -EBUSY;
		}
	}

	for (size_t i = 0; i < n; i++) {
		struct udc_fx3_ring *r = ep_ring(dev, scks[i]);
		uint8_t sck = USB_EP_GET_IDX(scks[i]);

		r->owner = cfg->addr;
		r->stream = i + 1U;
		if (i > 0U) {
			uib_wr(dev,
			       USB_EP_DIR_IS_IN(cfg->addr) ? EEPM_ENDPOINT(sck)
							   : IEPM_ENDPOINT(sck),
			       mps);
			udc_fx3_ring_start(dev, scks[i]);
		}
		uib_wr(dev, mapped_stream(scks[i]),
		       MAP_ENABLE | FIELD_PREP(MAP_EP, idx) | FIELD_PREP(MAP_STREAM, i + 1U));
	}

	return 0;
}

/*
 * Unmap a socket's stream (the SDK's CyU3PUsbChangeMapping): request the
 * unmap, drop the mapping, wait until the endpoint's stream state machine
 * lets go of it.
 */
static void udc_fx3_stream_unmap(const struct device *dev, uint8_t sck)
{
	uint32_t off = mapped_stream(sck);

	if ((uib_rd(dev, off) & MAP_ENABLE) == 0U) {
		return;
	}
	uib_set(dev, off, MAP_UNMAP);
	uib_clr(dev, off, MAP_ENABLE);
	for (int t = 0; (uib_rd(dev, off) & MAP_UNMAPPED) == 0U; t++) {
		if (t == 100) {
			LOG_WRN("socket 0x%02x unmap timed out", sck);
			break;
		}
		k_busy_wait(1);
	}
	uib_wr(dev, off, 0U);
}

/*
 * Reset a SuperSpeed endpoint's sequence number to 0 (TRM 10.16.8
 * PROT_SEQ_NUM), after enabling it and on clearing a halt.
 */
static void udc_fx3_ss_seq_reset(const struct device *dev, uint8_t ep)
{
	uib_wr(dev, PROT_SEQ_NUM,
	       FIELD_PREP(SEQ_ENDPOINT, USB_EP_GET_IDX(ep)) |
		       (USB_EP_DIR_IS_IN(ep) ? SEQ_DIR_IN : 0U) | SEQ_WRITE);
	for (int t = 0; (uib_rd(dev, PROT_SEQ_NUM) & SEQ_VALID) == 0U; t++) {
		if (t == 100) {
			LOG_WRN("ep 0x%02x sequence number reset timed out", ep);
			return;
		}
		k_busy_wait(1);
	}
}

/*
 * The protocol layer's half of a SuperSpeed endpoint (TRM 10.16.11-12,
 * and the SDK's CyU3PSetEpConfig for the encodings): valid, its type,
 * the packets per burst (minus one) and, for isochronous, the packets
 * per service interval (burst times Mult, up to 48).
 */
static void udc_fx3_ss_ep_enable(const struct device *dev, struct udc_ep_config *const cfg,
				 uint32_t ss_type)
{
	uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	uint32_t cs2 =
		FIELD_PREP(SSEP_CS2_TYPE, ss_type) | FIELD_PREP(SSEP_CS2_MAXBURST, cfg->ss_burst);

	if (ss_type == 0U) {
		cs2 |= FIELD_PREP(SSEP_CS2_ISOINPKS, (cfg->ss_burst + 1U) * (cfg->ss_mult + 1U));
	}

	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		uib_wr(dev, PROT_EPI_CS2(idx), cs2);
	} else {
		uib_wr(dev, PROT_EPO_CS2(idx), cs2);
	}
	uib_wr(dev, prot_ep_cs1(cfg->addr), ssep_cs1(cfg));
	udc_fx3_ss_seq_reset(dev, cfg->addr);
}

static int udc_fx3_ep_enable(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	uint16_t mps = udc_mps_ep_size(cfg);
	uint32_t extra = USB_MPS_ADDITIONAL_TRANSACTIONS(cfg->mps);
	uint32_t isoinpks = 0U;
	uint32_t ss_type;
	uint32_t type;

	if (idx == 0U) {
		return 0;
	}

	switch (cfg->attributes & USB_EP_TRANSFER_TYPE_MASK) {
	case USB_EP_TYPE_ISO:
		type = 1U;
		ss_type = 0U;
		/* At SuperSpeed, bursts per interval as the SDK sets it. */
		isoinpks = priv->speed_ss ? 1U + cfg->ss_mult : 1U + extra;
		if ((extra != 0U) && (idx != 3U) && (idx != 7U)) {
			return -ENOTSUP;
		}
		break;
	case USB_EP_TYPE_BULK:
		type = 2U;
		ss_type = 2U;
		break;
	case USB_EP_TYPE_INTERRUPT:
		type = 3U;
		ss_type = 1U;
		if (extra != 0U) {
			return -ENOTSUP;
		}
		break;
	default:
		return -ENOTSUP;
	}

	udc_fx3_sck_reset(dev, cfg->addr);
	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		uib_wr(dev, EEPM_ENDPOINT(idx), mps);
	} else {
		uib_wr(dev, IEPM_ENDPOINT(idx), mps);
	}
	/* PAYLOAD 0 means 1024; writing 0 to the status bits leaves them. */
	uib_wr(dev, ep_cs(cfg->addr),
	       FIELD_PREP(EP_TYPE, type) | FIELD_PREP(EP_ISOINPKS, isoinpks) |
		       FIELD_PREP(EP_PAYLOAD, mps & EP_PAYLOAD) | EP_VALID);
	if (priv->speed_ss) {
		if (cfg->ss_streams != 0U) {
			int err = udc_fx3_streams_map(dev, cfg);

			if (err != 0) {
				return err;
			}
		}
		udc_fx3_ss_ep_enable(dev, cfg, ss_type);
	} else {
		udc_fx3_toggle_reset(dev, cfg->addr);
	}
	udc_fx3_ring_start(dev, cfg->addr);

	LOG_DBG("Enable ep 0x%02x type %u mps %u", cfg->addr, type, mps);
	return 0;
}

static int udc_fx3_ep_disable(const struct device *dev, struct udc_ep_config *const cfg)
{
	if (USB_EP_GET_IDX(cfg->addr) != 0U) {
		uint8_t scks[NUM_STREAMS];
		size_t n = ep_scks(dev, cfg, scks);

		uib_wr(dev, ep_cs(cfg->addr), uib_rd(dev, ep_cs(cfg->addr)) & ~EP_VALID);
		/* Writing 0 leaves the status bits, which clear on writing 1. */
		uib_wr(dev, prot_ep_cs1(cfg->addr), 0U);
		for (size_t i = 0; i < n; i++) {
			struct udc_fx3_ring *r = ep_ring(dev, scks[i]);

			if (r->stream != 0U) {
				udc_fx3_stream_unmap(dev, scks[i]);
			}
			udc_fx3_ring_cancel(dev, scks[i], -ECONNABORTED);
			r->owner = scks[i];
			r->stream = 0U;
		}
		udc_ep_set_busy(cfg, false);
	}

	LOG_DBG("Disable ep 0x%02x", cfg->addr);
	return 0;
}

static int udc_fx3_ep_set_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (USB_EP_GET_IDX(cfg->addr) != 0U) {
		if (priv->speed_ss) {
			uib_wr(dev, prot_ep_cs1(cfg->addr), ssep_cs1(cfg) | SSEP_STALL);
		} else {
			uib_set(dev, ep_cs(cfg->addr), EP_STALL);
		}
		cfg->stat.halted = true;
		LOG_DBG("Halt ep 0x%02x", cfg->addr);
		return 0;
	}

	/*
	 * Protocol stall: both directions stall until the next SETUP, which
	 * the interrupt clears (as the SDK does).
	 */
	priv->setup_acked = true;
	if (priv->speed_ss) {
		uib_set(dev, PROT_EPI_CS1(0), SSEP_STALL);
		uib_set(dev, PROT_EPO_CS1(0), SSEP_STALL);
		uib_set(dev, PROT_CS, PROT_CS_SETUP_CLR_BUSY);
	} else {
		uib_set(dev, DEV_EPI_CS(0), EP_STALL);
		uib_set(dev, DEV_EPO_CS(0), EP_STALL);
		uib_set(dev, DEV_CS, DEV_CS_SETUP_CLR_BUSY);
	}
	LOG_DBG("Stall ep 0x%02x", cfg->addr);

	return 0;
}

static int udc_fx3_ep_clear_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if ((USB_EP_GET_IDX(cfg->addr) != 0U) && priv->speed_ss) {
		uib_wr(dev, prot_ep_cs1(cfg->addr), ssep_cs1(cfg));
		udc_fx3_ss_seq_reset(dev, cfg->addr);
	} else if (USB_EP_GET_IDX(cfg->addr) != 0U) {
		uib_clr(dev, ep_cs(cfg->addr), EP_STALL);
		udc_fx3_toggle_reset(dev, cfg->addr);
	}
	cfg->stat.halted = false;

	/* Start what was queued while the endpoint was halted. */
	atomic_or(&priv->ep_queued, (atomic_val_t)ep_bit(cfg->addr));
	k_event_post(&priv->events, EVT_EP);

	LOG_DBG("Clear halt ep 0x%02x", cfg->addr);
	return 0;
}

static int udc_fx3_set_address(const struct device *dev, const uint8_t addr)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	/* The controller has already taken the address (see the top). */
	if (addr != priv->addr) {
		LOG_DBG("address %u, controller has %u", addr, priv->addr);
	}

	return 0;
}

/*
 * USB 2.0 test modes Test_J, Test_K, Test_SE0_NAK and Test_Packet (TRM
 * 10.11.1, DEV_CS TEST_MODE, the same values as the USB 2.0 test selectors).
 * Test_Force_Enable is for hubs only. Leaving a test mode needs a power
 * cycle.
 */
static int udc_fx3_ss_link_policy(const struct device *dev, const enum udc_ss_link_policy u1,
				  const enum udc_ss_link_policy u2)
{
	const struct udc_fx3_config *config = dev->config;
	struct udc_fx3_data *priv = udc_get_private(dev);
	unsigned int key;

	if (!config->ss) {
		return -ENOTSUP;
	}

	key = irq_lock();
	priv->u1_policy = u1;
	priv->u2_policy = u2;
	if (priv->speed_ss) {
		uib_wr(dev, LNK_DEVICE_POWER_CONTROL, udc_fx3_ux_policy(priv));
	}
	irq_unlock(key);

	return 0;
}

/* U1 or U2 from U0 (LGO_U1/U2 to the host), U0 from U1 or U2 (TRM 10.15.13) */
static int udc_fx3_ss_link_request(const struct device *dev, const enum udc_ss_link_state state)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	unsigned int key;
	uint8_t st;
	int ret = 0;

	if (!priv->speed_ss) {
		return -EPERM;
	}

	key = irq_lock();
	st = FIELD_GET(LTSSM_STATE, uib_rd(dev, LNK_LTSSM_STATE));
	if (state == UDC_SS_LINK_U0) {
		if ((st == LTSSM_U1) || (st == LTSSM_U2)) {
			uib_wr(dev, LNK_DEVICE_POWER_CONTROL,
			       udc_fx3_ux_policy(priv) | PWR_EXIT_LP);
		} else if (st != LTSSM_U0) {
			ret = -EBUSY;
		}
	} else if (st != LTSSM_U0) {
		ret = -EBUSY;
	} else {
		uib_wr(dev, LNK_DEVICE_POWER_CONTROL,
		       udc_fx3_ux_policy(priv) |
			       ((state == UDC_SS_LINK_U1) ? PWR_TX_U1 : PWR_TX_U2));
	}
	irq_unlock(key);

	return ret;
}

static int udc_fx3_test_mode(const struct device *dev, const uint8_t mode, const bool dryrun)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (priv->speed_ss || (mode < USB_SFS_TEST_MODE_J) || (mode > USB_SFS_TEST_MODE_PACKET)) {
		return -ENOTSUP;
	}

	if (FIELD_GET(DEV_CS_TEST_MODE, uib_rd(dev, DEV_CS)) != 0U) {
		return -EALREADY;
	}

	if (!dryrun) {
		uib_wr(dev, DEV_CS,
		       (uib_rd(dev, DEV_CS) & ~DEV_CS_TEST_MODE) |
			       FIELD_PREP(DEV_CS_TEST_MODE, mode));
		LOG_DBG("Test mode %u", mode);
	}

	return 0;
}

static uint8_t udc_fx3_ltssm(const struct device *dev)
{
	return FIELD_GET(LTSSM_STATE, uib_rd(dev, LNK_LTSSM_STATE));
}

static int udc_fx3_host_wakeup(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (!udc_is_suspended(dev)) {
		return -ENOTSUP;
	}

	if (priv->speed_ss) {
		/*
		 * Leave U3 (the SDK's CyU3PUsbSetLinkPowerState). The exit
		 * through Recovery took 640 to 824 us with a Linux host;
		 * give it 20 ms.
		 */
		if (udc_fx3_ltssm(dev) != LTSSM_U3) {
			return -ENOTSUP;
		}
		uib_set(dev, LNK_DEVICE_POWER_CONTROL, PWR_EXIT_LP);
		if (!WAIT_FOR(udc_fx3_ltssm(dev) == LTSSM_U0, U3_EXIT_TIMEOUT_US,
			      k_busy_wait(10))) {
			LOG_ERR("No U0 after U3 exit, LTSSM 0x%02x", udc_fx3_ltssm(dev));
			return -EIO;
		}

		return 0;
	}

	/* Drive K for 10 to 15 ms (TRM 10.11.3, DEV_PWR_CS SIGRSUME) */
	uib_set(dev, DEV_PWR_CS, DEV_PWR_SIGRSUME);
	k_msleep(12);
	uib_clr(dev, DEV_PWR_CS, DEV_PWR_SIGRSUME);

	return 0;
}

/*
 * Function Wake device notification: the TP words as the SDK's
 * CyU3PUsbSendDevNotification(1, iface, 0) builds them.
 */
static int udc_fx3_function_wake(const struct device *dev, const uint8_t iface)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint8_t addr;

	if (!priv->speed_ss || (udc_fx3_ltssm(dev) != LTSSM_U0)) {
		return -ENOTSUP;
	}

	addr = FIELD_GET(PROT_CS_ADDR, uib_rd(dev, PROT_CS));
	uib_wr(dev, PROT_TP_DW(0), FIELD_PREP(TP_DEV_ADDR, addr) | TP_TYPE);
	uib_wr(dev, PROT_TP_DW(1),
	       TP_SUBTYPE_DEV_NOTIF | FIELD_PREP(TP_NOTIF_TYPE, TP_NOTIF_FUNCTION_WAKE) |
		       FIELD_PREP(TP_NOTIF_IFACE, iface));
	uib_wr(dev, PROT_TP_DW(2), 0U);
	uib_set(dev, PROT_LMP_OVERRIDE, LMP_OVERRIDE_TP_SEND);
	/* The bit clears once the TP is sent (read back 10 us later) */
	if (!WAIT_FOR((uib_rd(dev, PROT_LMP_OVERRIDE) & LMP_OVERRIDE_TP_SEND) == 0U,
		      TP_SEND_TIMEOUT_US, k_busy_wait(1))) {
		LOG_ERR("Function Wake notification not sent");
		return -EIO;
	}

	return 0;
}

static enum udc_bus_speed udc_fx3_device_speed(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (priv->speed_ss) {
		return UDC_BUS_SPEED_SS;
	}

	return priv->speed_hs ? UDC_BUS_SPEED_HS : UDC_BUS_SPEED_FS;
}

/*
 * USB 3.0 PHY and link on (TRM 6.9.1-6.9.2 and the USB 3.0 branch of the
 * boot firmware's PHY enable), with the link timers the SDK library's
 * CyFx3Usb3LnkSetup sets (from its disassembly; offsets not in the TRM).
 */
static void udc_fx3_ss_enable(const struct device *dev)
{
	static const struct {
		uint16_t off;
		uint32_t val;
	} lnk_timers[] = {
		{0x309CU, 0x2710U}, {0x3080U, 0x2710U}, {0x3084U, 0x00FA004BU},
		{0x30C4U, 0x4E2U},  {0x3078U, 0x7DU},   {0x30E8U, 0x00FFFFFFU},
	};
	struct udc_fx3_data *priv = udc_get_private(dev);
	/* On a retry the USB 2.0 connection stays up meanwhile. */
	bool usb2 = (uib_rd(dev, OTG_CTRL) & OTG_DEV_ENABLE) != 0U;
	unsigned int key;
	int err;

	uib_wr(dev, LNK_INTR, UINT32_MAX);
	uib_wr(dev, PROT_INTR, UINT32_MAX);
	priv->force_pm_accept = false;
	priv->ss_link = UDC_SS_LINK_U0;
	uib_wr(dev, LNK_DEVICE_POWER_CONTROL, udc_fx3_ux_policy(priv));
	for (size_t i = 0; i < ARRAY_SIZE(lnk_timers); i++) {
		uib_wr(dev, lnk_timers[i].off, lnk_timers[i].val);
	}
	uib_wr(dev, PROT_LMP_PORT_CAP_TIMER, LMP_TIMER_18_5US);
	uib_wr(dev, PROT_LMP_PORT_CFG_TIMER, LMP_TIMER_18_5US | LMP_TX_DISABLE);
	uib_set(dev, LNK_COMPLIANCE_PATTERN_8, CP8_LFPS);
	uib_wr(dev, LNK_PHY_CONF, PHY_CONF_TERM_OFF);
	priv->speed_ss = false;
	priv->lmp_cap = false;
	priv->lmp_cfg = false;
	priv->ltssm = 0U;
	priv->ss_suspended = false;

	/* The LTSSM is held in SS.Disabled while the PHY comes up. */
	key = irq_lock();
	uib_wr(dev, LNK_LTSSM_STATE, LTSSM_OVERRIDE_EN);
	uib_set(dev, OTG_CTRL, OTG_SSDEV_ENABLE);
	k_busy_wait(100);
	uib_wr(dev, LNK_CONF,
	       (uib_rd(dev, LNK_CONF) & ~LNK_EPM_FIRST_DELAY) |
		       FIELD_PREP(LNK_EPM_FIRST_DELAY, 15U) | LNK_LDN_DETECTION);
	priv->mpll_reset = uib_rd(dev, LNK_PHY_MPLL_STATUS);
	uib_wr(dev, LNK_PHY_MPLL_STATUS, MPLL_SDK | MPLL_SSC_EN);
	err = udc_fx3_ss_phy_write(dev, 0x0030, 0x00C0);
	(void)udc_fx3_ss_phy_write(dev, 0x1005, 0x0000);
	priv->rx_valid_off = false;
	uib_clr(dev, LNK_LTSSM_STATE, LTSSM_OVERRIDE_EN);
	uib_wr(dev, LNK_PHY_CONF, PHY_CONF_TERM_ON);
	k_busy_wait(100);
	uib_clock_set(UIB_CLK_SRC_USB3_PHY, usb2 ? UIB_CLK_SRC_USB2_PHY : UIB_CLK_SRC_USB3_PHY);
	uib_wr(dev, LNK_INTR_MASK,
	       LNK_STATE_CHG | LNK_LGO_U3 | LNK_CONNECT | LNK_DISCONNECT | LNK_RESET);
	uib_wr(dev, PROT_INTR_MASK,
	       PROT_LMP_RCV | PROT_LMP_PORT_CAP | PROT_LMP_PORT_CFG | PROT_TIMEOUT_PORT_CAP |
		       PROT_TIMEOUT_PORT_CFG | PROT_SUTOK |
		       (IS_ENABLED(CONFIG_UDC_ENABLE_SOF) ? PROT_ITP : 0U));
	uib_wr(dev, UIB_INTR_MASK,
	       (usb2 ? uib_rd(dev, UIB_INTR_MASK) : 0U) | UIB_INTR_LNK | UIB_INTR_PROT);
	irq_unlock(key);

	if (err != 0) {
		LOG_ERR("USB 3.0 PHY write failed (%d)", err);
	}
}

static void udc_fx3_hs_enable(const struct device *dev)
{
	unsigned int key;

	/* USB 2.0 PHY enable (SDK CyFx3BootUsbPhyEnable, USB 2.0 branch). */
	uib_wr(dev, EHCI_PORTSC, PORTSC_WKOC_E);
	uib_clr(dev, DEV_EPI_CS(0), EP_VALID);
	uib_clr(dev, DEV_EPO_CS(0), EP_VALID);
	k_busy_wait(2);
	uib_wr(dev, OTG_CTRL, OTG_DEV_ENABLE);
	k_busy_wait(100);
	/*
	 * The SDK's high-speed transmitter tuning (CyFx3Usb2PhySetup writes
	 * 0x00D4A480): pre-emphasis on and HSDRVSLOPE 4 over the reset value
	 * (TRM 10.10.2).
	 */
	uib_wr(dev, PHY_CONF,
	       (uib_rd(dev, PHY_CONF) & ~PHY_CONF_HSDRVSLOPE) | PHY_CONF_PREEMDEPTH |
		       PHY_CONF_ENPRE | FIELD_PREP(PHY_CONF_HSDRVSLOPE, 4U));
	uib_wr(dev, PHY_CLK_AND_TEST, PHY_DATABUS16_8 | PHY_VLOAD | PHY_SUSPEND_N | PHY_EN_SWITCH);
	k_busy_wait(80);

	/* The endpoint memory clock moves to the PHY clock, then connect. */
	key = irq_lock();
	uib_clock_set(UIB_CLK_SRC_BUS, UIB_CLK_SRC_USB2_PHY);
	udc_fx3_ep0_enable_hw(dev);
	uib_wr(dev, DEV_CTL_INTR, UINT32_MAX);
	uib_wr(dev, DEV_CTL_INTR_MASK, DEV_CTL_EVENTS);
	uib_wr(dev, UIB_INTR_MASK, UIB_INTR_DEV_CTL);
	uib_clr(dev, DEV_PWR_CS, DEV_PWR_DISCON);
	irq_unlock(key);
}

/*
 * The USB 3.0 link failed: turn the USB 3.0 PHY and link off and connect
 * at USB 2.0 instead (TRM 6.9.3).
 */
static void udc_fx3_fallback(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	unsigned int key;

	priv->ss_fails++;
	if ((uib_rd(dev, OTG_CTRL) & OTG_DEV_ENABLE) != 0U) {
		/* A retry failed: only USB 3.0 off, USB 2.0 stays connected. */
		key = irq_lock();
		uib_wr(dev, LNK_LTSSM_STATE, LTSSM_OVERRIDE_EN);
		uib_clr(dev, OTG_CTRL, OTG_SSDEV_ENABLE | OTG_SSEPM_ENABLE);
		k_busy_wait(2);
		uib_clr(dev, UIB_INTR_MASK, UIB_INTR_LNK | UIB_INTR_PROT);
		uib_wr(dev, LNK_PHY_CONF, PHY_CONF_TERM_OFF);
		uib_wr(dev, LNK_PHY_MPLL_STATUS, priv->mpll_reset);
		uib_wr(dev, LNK_INTR_MASK, 0U);
		uib_wr(dev, LNK_INTR, UINT32_MAX);
		uib_wr(dev, PROT_INTR_MASK, 0U);
		uib_wr(dev, PROT_INTR, UINT32_MAX);
		uib_clock_set(UIB_CLK_SRC_BUS, UIB_CLK_SRC_USB2_PHY);
		priv->speed_ss = false;
		irq_unlock(key);
		LOG_INF("USB 3.0 retry %u failed", priv->ss_fails - 1U);
		return;
	}

	(void)udc_fx3_ss_phy_write(dev, 0x1005, 0x0000);

	key = irq_lock();
	/* The link held in SS.Disabled (override value 0). */
	uib_wr(dev, LNK_LTSSM_STATE, LTSSM_OVERRIDE_EN);
	k_busy_wait(2);
	uib_clock_set(UIB_CLK_SRC_BUS, UIB_CLK_SRC_BUS);
	k_busy_wait(2);
	uib_clr(dev, OTG_CTRL, OTG_SSDEV_ENABLE);
	k_busy_wait(2);
	uib_clr(dev, OTG_CTRL, OTG_SSEPM_ENABLE);
	uib_wr(dev, UIB_INTR_MASK, 0U);
	uib_wr(dev, LNK_PHY_CONF, PHY_CONF_TERM_OFF);
	uib_wr(dev, LNK_PHY_MPLL_STATUS, priv->mpll_reset);

	/* Power cycle the PHYs. */
	gctl_control_update(GCTL_CONTROL_USB_POWER_EN, 0U);
	k_busy_wait(5);
	gctl_control_update(0U, GCTL_CONTROL_USB_POWER_EN);
	k_busy_wait(10);

	uib_wr(dev, DEV_CTL_INTR, UINT32_MAX);
	uib_wr(dev, DEV_EP_INTR, UINT32_MAX);
	uib_wr(dev, LNK_INTR_MASK, 0U);
	uib_wr(dev, LNK_INTR, UINT32_MAX);
	uib_wr(dev, PROT_INTR_MASK, 0U);
	uib_wr(dev, PROT_INTR, UINT32_MAX);
	priv->speed_ss = false;
	irq_unlock(key);

	udc_fx3_sck_reset(dev, USB_CONTROL_EP_IN);
	udc_fx3_sck_reset(dev, USB_CONTROL_EP_OUT);
	udc_fx3_hs_enable(dev);
	LOG_INF("USB 3.0 link failed, connected at USB 2.0");
}

/* After a fallback: USB 2.0 off, then the USB 3.0 setup again. */
static void udc_fx3_back_to_ss(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	unsigned int key = irq_lock();

	uib_set(dev, DEV_PWR_CS, DEV_PWR_DISCON);
	uib_wr(dev, UIB_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR, UINT32_MAX);
	uib_clr(dev, DEV_EPI_CS(0), EP_VALID);
	uib_clr(dev, DEV_EPO_CS(0), EP_VALID);
	uib_wr(dev, OTG_CTRL, 0U);
	uib_clock_set(UIB_CLK_SRC_BUS, UIB_CLK_SRC_BUS);
	irq_unlock(key);

	udc_fx3_sck_reset(dev, USB_CONTROL_EP_IN);
	udc_fx3_sck_reset(dev, USB_CONTROL_EP_OUT);
	priv->ss_fails = 0U;
	priv->ss_retry = false;
	udc_fx3_ss_enable(dev);
	LOG_INF("VBUS removed, USB 3.0 again");
}

static int udc_fx3_enable(const struct device *dev)
{
	const struct udc_fx3_config *config = dev->config;

	if (config->ss) {
		struct udc_fx3_data *priv = udc_get_private(dev);

		priv->ss_fails = 0U;
		priv->ss_retry = false;
		udc_fx3_ss_enable(dev);
		LOG_DBG("Enable device %p (SuperSpeed)", dev);
		return 0;
	}

	udc_fx3_hs_enable(dev);
	LOG_DBG("Enable device %p", dev);
	return 0;
}

static int udc_fx3_disable(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	unsigned int key = irq_lock();

	uib_set(dev, DEV_PWR_CS, DEV_PWR_DISCON);
	/* USB 3.0 terminations off: left on, the next link start fails (TRM 6.8). */
	uib_wr(dev, LNK_PHY_CONF, PHY_CONF_TERM_OFF);
	uib_wr(dev, UIB_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR_MASK, 0U);
	uib_wr(dev, LNK_INTR_MASK, 0U);
	uib_wr(dev, PROT_INTR_MASK, 0U);
	uib_wr(dev, OTG_CTRL, 0U);
	uib_clock_set(UIB_CLK_SRC_BUS, UIB_CLK_SRC_BUS);
	priv->speed_ss = false;
	irq_unlock(key);

	LOG_DBG("Disable device %p", dev);
	return 0;
}

/*
 * Disconnect and hold the UIB block in reset, its interrupts masked. An
 * image started without a reset (from a debugger) finds the controller as
 * the last one left it: connected, with interrupts unmasked (start of
 * frame every 125 us) and sockets running.
 */
static void udc_fx3_quiesce(const struct device *dev)
{
	unsigned int key = irq_lock();

	uib_set(dev, DEV_PWR_CS, DEV_PWR_DISCON);
	uib_wr(dev, LNK_PHY_CONF, PHY_CONF_TERM_OFF);
	uib_wr(dev, UIB_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR_MASK, 0U);
	uib_wr(dev, DEV_EP_INTR_MASK, 0U);
	uib_wr(dev, LNK_INTR_MASK, 0U);
	uib_wr(dev, PROT_INTR_MASK, 0U);
	sys_write32(sys_read32(GCTL_IOPOWER_INTR_MASK) & ~GCTL_IOPOWER_VBUS,
		    GCTL_IOPOWER_INTR_MASK);
	irq_unlock(key);
	uib_wr(dev, OTG_CTRL, 0U);
	uib_wr(dev, UIB_POWER, 0U);
}

static int udc_fx3_init(const struct device *dev)
{
	const struct udc_fx3_config *config = dev->config;
	struct udc_fx3_data *priv = udc_get_private(dev);
	unsigned int key;
	int t;

	/* Disconnected, the UIB block in reset. */
	udc_fx3_quiesce(dev);
	k_busy_wait(10);

	/* D+/D- to the PHY, the UIB clocks from the bus clock, PHY power. */
	gctl_control_update(GCTL_CONTROL_ANALOG_SWITCH, 0U);
	uib_clock_set(UIB_CLK_SRC_BUS, UIB_CLK_SRC_BUS);
	gctl_control_update(0U, GCTL_CONTROL_USB_POWER_EN);
	k_busy_wait(100);

	/* UIB out of reset (TRM 10.9.4). */
	uib_wr(dev, UIB_POWER, UIB_POWER_RESETN);
	for (t = 0; (uib_rd(dev, UIB_POWER) & UIB_POWER_ACTIVE) == 0U; t++) {
		if (t == 1000) {
			LOG_ERR("UIB not active");
			return -EIO;
		}
		k_busy_wait(10);
	}

	uib_wr(dev, PHY_CLK_AND_TEST, PHY_DATABUS16_8 | PHY_VLOAD | PHY_SUSPEND_N | PHY_EN_SWITCH);
	uib_wr(dev, UIB_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR_MASK, 0U);
	uib_wr(dev, DEV_EP_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR, UINT32_MAX);
	uib_wr(dev, DEV_EP_INTR, UINT32_MAX);
	for (uint32_t ep = 1; ep < NUM_EPS_MAX; ep++) {
		uib_clr(dev, DEV_EPI_CS(ep), EP_VALID);
		uib_clr(dev, DEV_EPO_CS(ep), EP_VALID);
	}

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_OUT, USB_EP_TYPE_CONTROL, EP0_MPS, 0)) {
		LOG_ERR("Failed to enable control endpoint");
		return -EIO;
	}
	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_IN, USB_EP_TYPE_CONTROL, EP0_MPS, 0)) {
		LOG_ERR("Failed to enable control endpoint");
		return -EIO;
	}

	/* The stack's event callback is set now: interrupts may come in. */
	for (size_t i = 0; i < ARRAY_SIZE(config->irq); i++) {
		irq_enable(config->irq[i]);
	}

	/* VBUS changes from now on, and the present state once. */
	priv->vbus = false;
	key = irq_lock();
	sys_write32(GCTL_IOPOWER_VBUS, GCTL_IOPOWER_INTR);
	sys_write32(sys_read32(GCTL_IOPOWER_INTR_MASK) | GCTL_IOPOWER_VBUS, GCTL_IOPOWER_INTR_MASK);
	irq_unlock(key);
	k_event_post(&priv->events, EVT_VBUS);

	return 0;
}

static int udc_fx3_shutdown(const struct device *dev)
{
	const struct udc_fx3_config *config = dev->config;
	unsigned int key;

	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT)) {
		LOG_ERR("Failed to disable control endpoint");
		return -EIO;
	}
	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_IN)) {
		LOG_ERR("Failed to disable control endpoint");
		return -EIO;
	}

	key = irq_lock();
	sys_write32(sys_read32(GCTL_IOPOWER_INTR_MASK) & ~GCTL_IOPOWER_VBUS,
		    GCTL_IOPOWER_INTR_MASK);
	for (size_t i = 0; i < ARRAY_SIZE(config->irq); i++) {
		irq_disable(config->irq[i]);
	}
	irq_unlock(key);

	uib_wr(dev, UIB_POWER, 0U);
	gctl_control_update(GCTL_CONTROL_USB_POWER_EN, 0U);

	return 0;
}

static int udc_fx3_driver_preinit(const struct device *dev)
{
	const struct udc_fx3_config *config = dev->config;
	struct udc_fx3_data *priv = udc_get_private(dev);
	struct udc_data *data = dev->data;
	int err;

	k_mutex_init(&data->mutex);
	k_event_init(&priv->events);

	data->caps.hs = config->hs;
	data->caps.ss = config->ss;
	data->caps.mps0 = UDC_MPS0_64;
	data->caps.out_ack = true;
	data->caps.can_detect_vbus = true;
	data->caps.rwup = true;

	for (size_t i = 0; i < config->num_of_eps; i++) {
		struct udc_ep_config *out = &config->ep_cfg_out[i];
		struct udc_ep_config *in = &config->ep_cfg_in[i];

		out->caps.out = 1;
		in->caps.in = 1;
		if (i == 0) {
			out->caps.control = 1;
			out->caps.mps = EP0_MPS;
			in->caps.control = 1;
			in->caps.mps = EP0_MPS;
		} else {
			out->caps.bulk = 1;
			out->caps.interrupt = 1;
			out->caps.iso = 1;
			out->caps.mps = config->hs ? 1024U : 64U;
			in->caps.bulk = 1;
			in->caps.interrupt = 1;
			in->caps.iso = 1;
			in->caps.mps = config->hs ? 1024U : 64U;
			/*
			 * Up to 3 packets per microframe, and at SuperSpeed
			 * isochronous Mult, on EP3 and EP7 only (TRM 10.11.6,
			 * the SDK's CyU3PSetEpConfig). Bursts of up to 16
			 * packets on all endpoints (MAXBURST, TRM 10.16.12).
			 */
			out->caps.high_bandwidth = config->hs && ((i == 3) || (i == 7));
			in->caps.high_bandwidth = config->hs && ((i == 3) || (i == 7));
			out->caps.ss_max_burst = config->ss ? 16U : 0U;
			in->caps.ss_max_burst = config->ss ? 16U : 0U;
			out->caps.ss_max_streams =
				config->ss ? CONFIG_UDC_INFINEON_FX3_MAX_STREAMS : 0U;
			in->caps.ss_max_streams =
				config->ss ? CONFIG_UDC_INFINEON_FX3_MAX_STREAMS : 0U;
			/* The top sockets carry streams, their endpoints are not offered. */
			if (i >= config->num_of_eps - STREAM_SCKS) {
				out->caps.bulk = 0;
				out->caps.interrupt = 0;
				out->caps.iso = 0;
				in->caps.bulk = 0;
				in->caps.interrupt = 0;
				in->caps.iso = 0;
			}
		}
		out->addr = USB_EP_DIR_OUT | i;
		in->addr = USB_EP_DIR_IN | i;

		err = udc_register_ep(dev, out);
		if (err == 0) {
			err = udc_register_ep(dev, in);
		}
		if (err != 0) {
			LOG_ERR("Failed to register endpoint");
			return err;
		}
	}

	err = fx3_dma_dscr_alloc(&priv->ep0_dscr[0]);
	if (err == 0) {
		err = fx3_dma_dscr_alloc(&priv->ep0_dscr[1]);
	}
	for (size_t i = 1; (i < config->num_of_eps) && (err == 0); i++) {
		priv->ring[0][i].owner = USB_EP_DIR_OUT | i;
		priv->ring[1][i].owner = USB_EP_DIR_IN | i;
		sys_slist_init(&priv->ring[0][i].pending);
		sys_slist_init(&priv->ring[1][i].pending);
		for (unsigned int j = 0; (j < RING) && (err == 0); j++) {
			err = fx3_dma_dscr_alloc(&priv->ring[0][i].dscr[j]);
			if (err == 0) {
				err = fx3_dma_dscr_alloc(&priv->ring[1][i].dscr[j]);
			}
		}
	}
	if (err != 0) {
		LOG_ERR("No DMA descriptors");
		return err;
	}

	udc_fx3_quiesce(dev);
	config->make_thread(dev);
	config->irq_config();

	return 0;
}

static void udc_fx3_lock(const struct device *dev)
{
	udc_lock_internal(dev, K_FOREVER);
}

static void udc_fx3_unlock(const struct device *dev)
{
	udc_unlock_internal(dev);
}

static const struct udc_api udc_fx3_api = {
	.lock = udc_fx3_lock,
	.unlock = udc_fx3_unlock,
	.device_speed = udc_fx3_device_speed,
	.init = udc_fx3_init,
	.enable = udc_fx3_enable,
	.disable = udc_fx3_disable,
	.shutdown = udc_fx3_shutdown,
	.set_address = udc_fx3_set_address,
	.host_wakeup = udc_fx3_host_wakeup,
	.test_mode = udc_fx3_test_mode,
	.ss_link_policy = udc_fx3_ss_link_policy,
	.ss_link_request = udc_fx3_ss_link_request,
	.function_wake = udc_fx3_function_wake,
	.ep_enable = udc_fx3_ep_enable,
	.ep_disable = udc_fx3_ep_disable,
	.ep_set_halt = udc_fx3_ep_set_halt,
	.ep_clear_halt = udc_fx3_ep_clear_halt,
	.ep_enqueue = udc_fx3_ep_enqueue,
	.ep_dequeue = udc_fx3_ep_dequeue,
};

#define UDC_FX3_DEVICE_DEFINE(n)                                                                   \
	BUILD_ASSERT(DT_INST_PROP(n, num_bidir_endpoints) <= NUM_EPS_MAX);                         \
	BUILD_ASSERT(DT_INST_PROP(n, num_bidir_endpoints) > STREAM_SCKS + 1U,                      \
		     "No endpoints left besides the stream sockets");                              \
                                                                                                   \
	K_KERNEL_STACK_DEFINE(udc_fx3_stack_##n, CONFIG_UDC_INFINEON_FX3_STACK_SIZE);              \
                                                                                                   \
	static void udc_fx3_irq_config_##n(void)                                                   \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, 0, irq), DT_INST_IRQ_BY_IDX(n, 0, priority),     \
			    udc_fx3_dma_isr, DEVICE_DT_INST_GET(n), 0);                            \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, 1, irq), DT_INST_IRQ_BY_IDX(n, 1, priority),     \
			    udc_fx3_core_isr, DEVICE_DT_INST_GET(n), 0);                           \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, 2, irq), DT_INST_IRQ_BY_IDX(n, 2, priority),     \
			    udc_fx3_power_isr, DEVICE_DT_INST_GET(n), 0);                          \
	}                                                                                          \
                                                                                                   \
	static void udc_fx3_make_thread_##n(const struct device *dev)                              \
	{                                                                                          \
		struct udc_fx3_data *priv = udc_get_private(dev);                                  \
                                                                                                   \
		k_thread_create(&priv->thread_data, udc_fx3_stack_##n,                             \
				K_KERNEL_STACK_SIZEOF(udc_fx3_stack_##n), udc_fx3_thread,          \
				(void *)dev, NULL, NULL,                                           \
				K_PRIO_COOP(CONFIG_UDC_INFINEON_FX3_THREAD_PRIORITY), K_ESSENTIAL, \
				K_NO_WAIT);                                                        \
		k_thread_name_set(&priv->thread_data, dev->name);                                  \
	}                                                                                          \
                                                                                                   \
	static struct udc_ep_config ep_cfg_out_##n[DT_INST_PROP(n, num_bidir_endpoints)];          \
	static struct udc_ep_config ep_cfg_in_##n[DT_INST_PROP(n, num_bidir_endpoints)];           \
                                                                                                   \
	static const struct udc_fx3_config udc_fx3_config_##n = {                                  \
		.uib = DT_INST_REG_ADDR_BY_IDX(n, 0),                                              \
		.uibin = DT_INST_REG_ADDR_BY_IDX(n, 1),                                            \
		.num_of_eps = DT_INST_PROP(n, num_bidir_endpoints),                                \
		.ep_cfg_in = ep_cfg_in_##n,                                                        \
		.ep_cfg_out = ep_cfg_out_##n,                                                      \
		.irq_config = udc_fx3_irq_config_##n,                                              \
		.irq = {DT_INST_IRQ_BY_IDX(n, 0, irq), DT_INST_IRQ_BY_IDX(n, 1, irq),              \
			DT_INST_IRQ_BY_IDX(n, 2, irq)},                                            \
		.make_thread = udc_fx3_make_thread_##n,                                            \
		.hs = DT_INST_ENUM_IDX_OR(n, maximum_speed, 2) >= 2,                               \
		.ss = DT_INST_ENUM_IDX_OR(n, maximum_speed, 2) >= 3,                               \
	};                                                                                         \
                                                                                                   \
	static struct udc_fx3_data udc_priv_##n;                                                   \
                                                                                                   \
	static struct udc_data udc_data_##n = {                                                    \
		.mutex = Z_MUTEX_INITIALIZER(udc_data_##n.mutex),                                  \
		.priv = &udc_priv_##n,                                                             \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, udc_fx3_driver_preinit, NULL, &udc_data_##n, &udc_fx3_config_##n, \
			      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &udc_fx3_api);

DT_INST_FOREACH_STATUS_OKAY(UDC_FX3_DEVICE_DEFINE)
