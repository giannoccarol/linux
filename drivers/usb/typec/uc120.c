// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lattice UC120 USB Type-C CC and PD PHY (iCE5LP2K)
 *
 * SPI register protocol implementation based on the WOA-Project Ice5Lp2k clean-room
 * ice5lp_2k.sys replacement (Bingxing Wang, Gustave Monce). The start of the FPGA
 * and the roles of the switch's GPIOs are from WOA-Project LumiaUSBC (Googulator),
 * the USB PD part comes from the 3.10 kernel of the Lumia 950 XL.
 *
 * The FPGA finds out what is attached and takes care of the PD messages up to
 * the GoodCRC. The rest of USB PD 2.0 is here: the 5 V contract as source and
 * as sink, the role swaps that docks ask for and the DisplayPort alternate
 * mode, up to the hot plug detect of the bridge.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pm_wakeirq.h>
#include <linux/power_supply.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/usb.h>
#include <linux/usb/pd.h>
#include <linux/usb/pd_vdo.h>
#include <linux/usb/role.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/workqueue.h>

/* Write: the length of the message in the FIFO, which sends it */
#define UC120_REG_TX_CMD		0
#define UC120_REG_STATUS		1
#define UC120_STATUS_LEN		GENMASK(4, 0)
#define UC120_STATUS_CODE		GENMASK(7, 5)
#define UC120_REG_INT			2
#define UC120_INT_TX			BIT(0)
#define UC120_INT_RX			BIT(1)
#define UC120_INT_STATE			GENMASK(5, 2)
#define UC120_INT_CURRENT		GENMASK(7, 6)
#define UC120_REG_INT_MASK		3
#define UC120_REG_CTRL			4
#define UC120_CTRL_IRQ_EN		BIT(0)
#define UC120_CTRL_UNATTACHED		BIT(1)
#define UC120_CTRL_PD_EN		BIT(7)
#define UC120_CTRL_INIT			0x06
#define UC120_REG_ROLE			5
#define UC120_ROLE_SOURCE		BIT(0)
#define UC120_ROLE_DFP			BIT(2)
#define UC120_ROLE_READBACK		GENMASK(4, 3)
#define UC120_ROLE_INIT			BIT(3)
#define UC120_ROLE_VCONN		BIT(5)
#define UC120_ROLE_VBUS			BIT(6)
#define UC120_ROLE_RESET		BIT(7)
#define UC120_REG_CC			7
#define UC120_CC_CURRENT		GENMASK(5, 4)
#define UC120_CC_REVERSE		BIT(6)
#define UC120_REG_13			13
#define UC120_REG_13_INIT		0x02
#define UC120_REG_TX_FIFO		16
#define UC120_REG_RX_FIFO		17
#define UC120_REG_CAL_BASE		18
#define UC120_NUM_REGS			32

/* UC120_STATUS_CODE */
#define UC120_CODE_OK			0
#define UC120_CODE_HARD_RESET		5
#define UC120_CODE_TX_DISCARDED		6	/* A message came first */
#define UC120_CODE_RX_TX_DISCARDED	7	/* ... and here it is */

/* UC120_INT_STATE */
#define UC120_STATE_DETACH_A		1
#define UC120_STATE_DFP_VBUS		2
#define UC120_STATE_DFP_CABLE		3
#define UC120_STATE_DETACH_B		4
#define UC120_STATE_UFP			5
#define UC120_STATE_AUDIO		6
#define UC120_STATE_DEBUG		7
#define UC120_STATE_PWR_ACC		8

/* Events of our own next to those, from the messages and from the current */
#define UC120_EVENT_HARD_RESET		100
#define UC120_EVENT_CURRENT		101

#define UC120_CUR_1_5A			2
#define UC120_CUR_3_0A			3

#define UC120_FW_NAME			"lattice/ice5lp_2k_cal.bin"
#define UC120_SPI_RETRIES		3
#define UC120_SPI_MAX_LEN		32
#define UC120_CC_DEBOUNCE_MS		150
#define UC120_VBUS_DEBOUNCE_MS		500
#define UC120_SUPPLY_ON_MS		100

/* Edges of the interrupt can be missed while something is attached */
#define UC120_POLL_MS			2000

/* How often a FPGA that doesn't answer is started again, every two seconds */
#define UC120_MAX_STARTS		30

#define UC120_RX_QUEUE			8
#define UC120_TX_TRIES			3
#define UC120_CAPS_TRIES		50
#define UC120_REQUEST_TRIES		3
#define UC120_VDM_TRIES			3
#define UC120_VDM_BUSY_TRIES		10
#define UC120_HARD_RESETS		3

/* A source that resets this often in this time is taken without USB PD */
#define UC120_SINK_RESETS		2
#define UC120_SINK_RESETS_MS		10000

static bool pd = true;
module_param(pd, bool, 0644);
MODULE_PARM_DESC(pd, "USB PD, as source and as sink");

static bool dp_alt_mode = true;
module_param(dp_alt_mode, bool, 0644);
MODULE_PARM_DESC(dp_alt_mode, "DisplayPort alternate mode");

static bool pr_swap = true;
module_param(pr_swap, bool, 0644);
MODULE_PARM_DESC(pr_swap, "Let a powered dock charge the phone");

static unsigned int max_current_ma = 1500;
module_param(max_current_ma, uint, 0644);
MODULE_PARM_DESC(max_current_ma, "Most to take from a source: VBUS of some 3 A chargers sags");

enum uc120_state {
	UC120_DETACHED,
	UC120_ACCESSORY,
	UC120_ATTACHED,		/* Without PD, or not yet */
	UC120_CONTRACT,		/* With a PD contract */
	UC120_DISPLAYPORT,	/* ... and DisplayPort */
};

static const char * const uc120_state_names[] = {
	[UC120_DETACHED] = "detached",
	[UC120_ACCESSORY] = "accessory",
	[UC120_ATTACHED] = "attached",
	[UC120_CONTRACT] = "contract",
	[UC120_DISPLAYPORT] = "displayport",
};

/* The switch of the high speed lanes */
enum uc120_lanes {
	UC120_LANES_OFF,
	UC120_LANES_USB,
	UC120_LANES_DP,
};

struct uc120 {
	struct spi_device *spi;
	struct typec_capability cap;
	struct typec_port *port;
	struct typec_partner *partner;
	struct gpio_desc *orient_gpio;
	struct gpio_desc *amsel_gpio;
	struct gpio_desc *enable_gpio;
	struct clk *xtal;
	struct power_supply *usb_psy;
	const char *usb_psy_name;
	struct regulator *vbus;
	struct regulator *vconn;
	struct usb_role_switch *role_sw;
	struct typec_mux *dp_mux;
	struct notifier_block psy_nb;
	struct dentry *debugfs;
	struct fwnode_handle *connector;

	/* What the phone is, from the connector's node */
	bool pd;
	u32 source_pdo;
	u32 sink_pdo;
	u32 identity[3];
	unsigned int num_identity;
	u32 dp_vdo;
	u8 cal[10];

	struct workqueue_struct *wq;
	struct delayed_work work;

	struct mutex lock;		/* The registers and all that follows */
	u8 *tx_buf, *rx_buf;
	bool ready;			/* The FPGA answers */
	bool stopping;
	unsigned int starts;
	u8 ctrl;
	u8 role;

	enum uc120_state state;
	enum typec_role pwr_role;
	enum typec_data_role data_role;
	enum usb_role usb_role;		/* None without a cable */
	bool vbus_on;			/* Ours */
	bool vconn_on;
	bool reverse;
	u8 rp;
	int event;
	u8 event_cc;
	int current_ua;			/* As told to the charger */
	int contract_ua;		/* -1: no contract as a sink */
	u32 partner_pdo;
	bool vbus_lost;
	unsigned long vbus_until;	/* The partner's VBUS may be away till then */

	struct pd_message rx[UC120_RX_QUEUE];
	unsigned int rx_head, rx_tail;
	int tx_code;			/* -1: not sent yet */
	unsigned int tx_id;

	unsigned int sink_resets;	/* Hard resets of the source */
	unsigned long sink_reset;
	bool messages;			/* PD messages get an answer */
	bool swapping;			/* The CC changes are ours */
	bool swap_failed;
	unsigned long no_swap_until;
	unsigned int hard_resets;

	bool discovering;
	bool hpd_pending;		/* It rose during the discovery */
	bool hpd;
	bool bridge_pending;		/* The bridge isn't there yet */
	struct usb_pd_identity partner_identity;
	u32 dp_mode;
	u32 dp_status;
	u32 dp_conf;
};

/* Registers */

static int uc120_spi(struct uc120 *uc, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = uc->tx_buf,
		.rx_buf = uc->rx_buf,
		.len = len,
	};
	int ret = -EIO, tries;

	for (tries = 0; tries < UC120_SPI_RETRIES && ret; tries++)
		ret = spi_sync_transfer(uc->spi, &xfer, 1);
	if (ret)
		dev_err_ratelimited(&uc->spi->dev, "SPI failed: %d\n", ret);

	return ret;
}

/*
 * Command, one dummy byte, then the data: one full duplex transfer, as the
 * vendor kernel's driver does it.
 */
static int uc120_read_bulk(struct uc120 *uc, u8 reg, void *val, size_t len)
{
	int ret;

	memset(uc->tx_buf, 0, 2 + len);
	uc->tx_buf[0] = reg << 3;
	ret = uc120_spi(uc, 2 + len);
	if (!ret)
		memcpy(val, uc->rx_buf + 2, len);

	return ret;
}

static int uc120_write_bulk(struct uc120 *uc, u8 reg, const void *val, size_t len)
{
	uc->tx_buf[0] = (reg << 3) | 1;
	memcpy(uc->tx_buf + 1, val, len);

	return uc120_spi(uc, 1 + len);
}

static int uc120_read(struct uc120 *uc, u8 reg, u8 *val)
{
	return uc120_read_bulk(uc, reg, val, 1);
}

static int uc120_write(struct uc120 *uc, u8 reg, u8 val)
{
	return uc120_write_bulk(uc, reg, &val, 1);
}

static void uc120_update_ctrl(struct uc120 *uc, u8 clear, u8 set)
{
	const u8 val = (uc->ctrl & ~clear) | set;

	if (val != uc->ctrl && !uc120_write(uc, UC120_REG_CTRL, val))
		uc->ctrl = val;
}

static void uc120_update_role(struct uc120 *uc, u8 clear, u8 set)
{
	const u8 val = (uc->role & ~clear) | set;

	if (val != uc->role && !uc120_write(uc, UC120_REG_ROLE, val))
		uc->role = val;
}

/* What is around the FPGA */

static int uc120_rp_ua(u8 rp)
{
	switch (rp) {
	case UC120_CUR_1_5A:
		return 1500000;
	case UC120_CUR_3_0A:
		return 3000000;
	default:
		/* Default USB: up to the detection of the charger */
		return 0;
	}
}

static enum typec_pwr_opmode uc120_opmode(u8 rp)
{
	switch (rp) {
	case UC120_CUR_1_5A:
		return TYPEC_PWR_MODE_1_5A;
	case UC120_CUR_3_0A:
		return TYPEC_PWR_MODE_3_0A;
	default:
		return TYPEC_PWR_MODE_USB;
	}
}

static struct power_supply *uc120_get_psy(struct uc120 *uc)
{
	if (!uc->usb_psy && uc->usb_psy_name)
		uc->usb_psy = power_supply_get_by_name(uc->usb_psy_name);

	return uc->usb_psy;
}

/* Tell the charger what it may take from the partner */
static void uc120_update_current(struct uc120 *uc)
{
	union power_supply_propval val = { };
	struct power_supply *psy = uc120_get_psy(uc);

	if (uc->state >= UC120_ATTACHED && uc->pwr_role == TYPEC_SINK) {
		if (uc->contract_ua >= 0)
			/* A dock may offer nothing until it is set up */
			val.intval = max(uc->contract_ua, 100000);
		else if (uc->data_role == TYPEC_HOST)
			/* A dock that took over VBUS, before the contract */
			val.intval = 500000;
		else
			val.intval = uc120_rp_ua(uc->rp);
		val.intval = min(val.intval, (int)max_current_ma * 1000);
	}

	if (!psy || val.intval == uc->current_ua)
		return;

	uc->current_ua = val.intval;
	power_supply_set_property(psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
}

static void uc120_supply(struct uc120 *uc, struct regulator *reg, bool *state,
			 bool on)
{
	int ret;

	if (!reg || *state == on)
		return;
	ret = on ? regulator_enable(reg) : regulator_disable(reg);
	if (ret) {
		dev_err(&uc->spi->dev, "%s supply %s failed: %d\n",
			reg == uc->vbus ? "VBUS" : "VCONN", on ? "on" : "off",
			ret);
		return;
	}
	*state = on;
}

static void uc120_set_vbus(struct uc120 *uc, bool on)
{
	uc120_supply(uc, uc->vbus, &uc->vbus_on, on);
}

static void uc120_set_vconn(struct uc120 *uc, bool on)
{
	if (on) {
		uc120_supply(uc, uc->vconn, &uc->vconn_on, true);
		uc120_update_role(uc, 0, UC120_ROLE_VCONN | UC120_ROLE_SOURCE);
	} else {
		uc120_update_role(uc, UC120_ROLE_VCONN, 0);
		uc120_supply(uc, uc->vconn, &uc->vconn_on, false);
	}
	typec_set_vconn_role(uc->port, on ? TYPEC_SOURCE : TYPEC_SINK);
}

static void uc120_set_pwr_role(struct uc120 *uc, enum typec_role role)
{
	uc->pwr_role = role;
	typec_set_pwr_role(uc->port, role);
}

static void uc120_set_usb_role(struct uc120 *uc, enum usb_role role)
{
	int ret;

	if (role == uc->usb_role)
		return;

	ret = usb_role_switch_set_role(uc->role_sw, role);
	if (ret)
		dev_err(&uc->spi->dev, "USB role switch failed: %d\n", ret);
	else
		uc->usb_role = role;
}

static void uc120_set_data_role(struct uc120 *uc, enum typec_data_role role)
{
	uc->data_role = role;
	uc120_set_usb_role(uc, role == TYPEC_HOST ? USB_ROLE_HOST : USB_ROLE_DEVICE);
	typec_set_data_role(uc->port, role);
}

static void uc120_set_lanes(struct uc120 *uc, enum uc120_lanes lanes)
{
	gpiod_set_value_cansleep(uc->orient_gpio, lanes && uc->reverse);
	/* High: USB alone. Low: DisplayPort, with USB on the other pair. */
	gpiod_set_value_cansleep(uc->amsel_gpio, lanes == UC120_LANES_USB);
	gpiod_set_value_cansleep(uc->enable_gpio, lanes != UC120_LANES_OFF);
}

/* Tell the bridge how the DisplayPort side stands */
static void uc120_update_bridge(struct uc120 *uc, bool irq)
{
	struct typec_displayport_data dp = {
		.status = uc->dp_status & ~(DP_STATUS_HPD_STATE | DP_STATUS_IRQ_HPD),
		.conf = uc->dp_conf,
	};
	struct typec_mux_state state = {
		.mode = TYPEC_STATE_USB,
	};
	int ret;

	/* Not at probe: the port has to work without the bridge as well */
	if (IS_ERR_OR_NULL(uc->dp_mux))
		uc->dp_mux = fwnode_typec_mux_get(uc->connector);
	uc->bridge_pending = PTR_ERR_OR_ZERO(uc->dp_mux) == -EPROBE_DEFER;
	if (uc->bridge_pending)
		return;

	if (uc->hpd) {
		dp.status |= DP_STATUS_HPD_STATE;
		if (irq)
			dp.status |= DP_STATUS_IRQ_HPD;
	}
	if (uc->dp_conf) {
		state.mode = TYPEC_MODAL_STATE(ilog2(DP_CONF_GET_PIN_ASSIGN(uc->dp_conf)));
		state.data = &dp;
	}

	ret = typec_mux_set(uc->dp_mux, &state);
	if (ret)
		dev_err(&uc->spi->dev, "DisplayPort bridge: %d\n", ret);
}

static void uc120_set_hpd(struct uc120 *uc, bool hpd)
{
	if (uc->hpd == hpd)
		return;

	uc->hpd = hpd;
	if (hpd)
		uc120_set_lanes(uc, UC120_LANES_DP);
	dev_info(&uc->spi->dev, "DisplayPort HPD %s\n", hpd ? "high" : "low");
	uc120_update_bridge(uc, false);
}

static void uc120_unregister_partner(struct uc120 *uc)
{
	if (!uc->partner)
		return;
	typec_unregister_partner(uc->partner);
	uc->partner = NULL;
}

static void uc120_register_partner(struct uc120 *uc,
				   enum typec_accessory accessory)
{
	struct typec_partner_desc desc = {
		.accessory = accessory,
		.identity = &uc->partner_identity,
	};

	uc120_unregister_partner(uc);
	memset(&uc->partner_identity, 0, sizeof(uc->partner_identity));
	uc->partner = typec_register_partner(uc->port, &desc);
	if (IS_ERR(uc->partner)) {
		dev_err(&uc->spi->dev, "partner register failed: %ld\n",
			PTR_ERR(uc->partner));
		uc->partner = NULL;
	}
}

/* Events of the FPGA, and messages */

static void uc120_poll_message(struct uc120 *uc, u8 events)
{
	struct pd_message *msg = &uc->rx[uc->rx_tail % UC120_RX_QUEUE];
	unsigned int len;
	u8 status, code;

	if (uc120_read(uc, UC120_REG_STATUS, &status))
		return;
	len = FIELD_GET(UC120_STATUS_LEN, status);
	code = FIELD_GET(UC120_STATUS_CODE, status);

	if (events & UC120_INT_RX) {
		switch (code) {
		case UC120_CODE_OK:
		case UC120_CODE_RX_TX_DISCARDED:
			if (len < sizeof(msg->header) || len > sizeof(*msg))
				break;
			if (uc->rx_tail - uc->rx_head >= UC120_RX_QUEUE)
				break;
			memset(msg, 0, sizeof(*msg));
			if (uc120_read_bulk(uc, UC120_REG_RX_FIFO, msg, len))
				break;
			if (len < sizeof(msg->header) +
				  pd_header_cnt_le(msg->header) * sizeof(u32))
				break;
			/* Not in PD 2.0, and their types mean something else */
			if (le16_to_cpu(msg->header) & PD_HEADER_EXT_HDR)
				break;
			uc->rx_tail++;
			break;
		case UC120_CODE_HARD_RESET:
			dev_info(&uc->spi->dev, "hard reset from the partner\n");
			uc->event = UC120_EVENT_HARD_RESET;
			break;
		}
		if (code == UC120_CODE_TX_DISCARDED ||
		    code == UC120_CODE_RX_TX_DISCARDED)
			uc->tx_code = code;
	}

	if ((events & UC120_INT_TX) && uc->tx_code < 0)
		uc->tx_code = code;
}

static void uc120_poll(struct uc120 *uc)
{
	u8 events, state, cc;

	if (uc120_read(uc, UC120_REG_INT, &events) || !events)
		return;

	if (events & (UC120_INT_TX | UC120_INT_RX))
		uc120_poll_message(uc, events);

	state = FIELD_GET(UC120_INT_STATE, events);
	/* All ones are left over from before the first attach */
	if (state <= UC120_STATE_PWR_ACC &&
	    (state || (events & UC120_INT_CURRENT)) &&
	    !uc120_read(uc, UC120_REG_CC, &cc)) {
		dev_dbg(&uc->spi->dev, "events %02x cc %02x\n", events, cc);
		uc->rp = FIELD_GET(UC120_CC_CURRENT, cc);
		if (state) {
			uc->event = state;
			uc->event_cc = cc;
		} else if (!uc->event) {
			uc->event = UC120_EVENT_CURRENT;
		}
	}

	/* Ice5Lp2k ISR always ACKs register 2 with 0xFF after the read. */
	uc120_write(uc, UC120_REG_INT, 0xff);
}

/* Nothing is left to talk to */
static bool uc120_gone(struct uc120 *uc)
{
	if (uc->stopping || uc->event == UC120_EVENT_HARD_RESET)
		return true;

	return !uc->swapping && (uc->event == UC120_STATE_DETACH_A ||
				 uc->event == UC120_STATE_DETACH_B);
}

static void uc120_clear_rx(struct uc120 *uc)
{
	uc->rx_head = uc->rx_tail;
}

static int uc120_send(struct uc120 *uc, u8 type, const u32 *objs, unsigned int n)
{
	struct pd_message msg = {
		.header = PD_HEADER_LE(type, uc->pwr_role, uc->data_role,
				       PD_REV20, uc->tx_id, n),
	};
	const size_t len = sizeof(msg.header) + n * sizeof(u32);
	unsigned long end;
	unsigned int i, tries;

	for (i = 0; i < n; i++)
		msg.payload[i] = cpu_to_le32(objs[i]);

	for (tries = 0; tries < UC120_TX_TRIES; tries++) {
		uc->tx_code = -1;
		uc120_write_bulk(uc, UC120_REG_TX_FIFO, &msg, len);
		uc120_write(uc, UC120_REG_TX_CMD, len);
		end = jiffies + msecs_to_jiffies(25);
		while (uc->tx_code < 0 && time_before(jiffies, end)) {
			usleep_range(200, 400);
			uc120_poll(uc);
		}
		if (uc->tx_code == UC120_CODE_OK)
			break;
	}

	dev_dbg(&uc->spi->dev, "tx %04x %08x: %d\n", le16_to_cpu(msg.header),
		n ? objs[0] : 0, uc->tx_code);
	if (uc->tx_code != UC120_CODE_OK)
		return -EIO;

	uc->tx_id = (uc->tx_id + 1) & PD_HEADER_ID_MASK;
	return 0;
}

static int uc120_send_ctrl(struct uc120 *uc, enum pd_ctrl_msg_type type)
{
	return uc120_send(uc, type, NULL, 0);
}

static int uc120_send_data(struct uc120 *uc, enum pd_data_msg_type type, u32 obj)
{
	return uc120_send(uc, type, &obj, 1);
}

/* Returns one with a message, zero without any in time */
static int uc120_receive(struct uc120 *uc, struct pd_message *msg, unsigned int ms)
{
	const unsigned long end = jiffies + msecs_to_jiffies(ms);

	for (;;) {
		if (uc->rx_head != uc->rx_tail) {
			*msg = uc->rx[uc->rx_head++ % UC120_RX_QUEUE];
			dev_dbg(&uc->spi->dev, "rx %04x %08x\n",
				le16_to_cpu(msg->header),
				pd_header_cnt_le(msg->header) ?
				le32_to_cpu(msg->payload[0]) : 0);
			return 1;
		}
		if (uc120_gone(uc))
			return -ENODEV;
		if (time_after(jiffies, end))
			return 0;
		usleep_range(300, 600);
		uc120_poll(uc);
	}
}

static bool uc120_is_ctrl(const struct pd_message *msg, enum pd_ctrl_msg_type type)
{
	return !pd_header_cnt_le(msg->header) && pd_header_type_le(msg->header) == type;
}

static bool uc120_is_data(const struct pd_message *msg, enum pd_data_msg_type type)
{
	return pd_header_cnt_le(msg->header) && pd_header_type_le(msg->header) == type;
}

static unsigned int uc120_ms_until(unsigned long end)
{
	const unsigned long now = jiffies;

	return time_before(now, end) ? jiffies_to_msecs(end - now) : 0;
}

/* The next control message, over any data that comes before it */
static int uc120_receive_ctrl(struct uc120 *uc, struct pd_message *msg, unsigned int ms)
{
	const unsigned long end = jiffies + msecs_to_jiffies(ms);
	int ret;

	do {
		ret = uc120_receive(uc, msg, uc120_ms_until(end));
		if (ret <= 0 || !pd_header_cnt_le(msg->header))
			return ret;
	} while (time_before(jiffies, end));

	return 0;
}

/* Returns one if the partner sends this one in time */
static int uc120_wait_ctrl(struct uc120 *uc, enum pd_ctrl_msg_type type, unsigned int ms)
{
	const unsigned long end = jiffies + msecs_to_jiffies(ms);
	struct pd_message msg;
	int ret;

	do {
		ret = uc120_receive_ctrl(uc, &msg, uc120_ms_until(end));
		if (ret <= 0 || uc120_is_ctrl(&msg, type))
			return ret;
	} while (time_before(jiffies, end));

	return 0;
}

/* USB PD */

static void uc120_handle_message(struct uc120 *uc, const struct pd_message *msg);

/*
 * A message that comes while the answer to one of ours is due. Some docks ask
 * for things of their own right after the contract and don't answer before
 * they get them.
 */
static void uc120_answer(struct uc120 *uc, const struct pd_message *msg)
{
	const u32 header = le32_to_cpu(msg->payload[0]);

	dev_dbg(&uc->spi->dev, "message %04x in between\n", le16_to_cpu(msg->header));

	if (uc120_is_data(msg, PD_DATA_VENDOR_DEF) && PD_VDO_SVDM(header) &&
	    PD_VDO_CMDT(header) == CMDT_INIT && PD_VDO_CMD(header) == CMD_ATTENTION) {
		/* For the end of the DisplayPort discovery */
		if (PD_VDO_VID(header) == USB_TYPEC_DP_SID &&
		    pd_header_cnt_le(msg->header) > 1 &&
		    (le32_to_cpu(msg->payload[1]) & DP_STATUS_HPD_STATE))
			uc->hpd_pending = true;
		return;
	}

	uc120_handle_message(uc, msg);
}

/* A structured VDM of ours, with the answer in @ack */
static int uc120_vdm(struct uc120 *uc, u16 svid, u8 cmd, const u32 *vdo,
		     struct pd_message *ack)
{
	const bool mode_cmd = cmd == CMD_ENTER_MODE || cmd >= DP_CMD_STATUS_UPDATE;
	const u32 msg[2] = {
		VDO(svid, 1, SVDM_VER_1_0, VDO_OPOS(mode_cmd ? 1 : 0) | cmd),
		vdo ? *vdo : 0,
	};
	unsigned int busy = 0, tries = 0;
	u32 header;
	int ret;

	for (;;) {
		ret = uc120_send(uc, PD_DATA_VENDOR_DEF, msg, vdo ? 2 : 1);
		if (ret)
			return ret;

		for (;;) {
			ret = uc120_receive(uc, ack, 200);
			if (ret <= 0)
				break;
			header = le32_to_cpu(ack->payload[0]);
			if (uc120_is_data(ack, PD_DATA_VENDOR_DEF) &&
			    PD_VDO_SVDM(header) && PD_VDO_CMD(header) == cmd &&
			    PD_VDO_CMDT(header) != CMDT_INIT)
				break;
			uc120_answer(uc, ack);
		}
		if (ret < 0)
			return ret;
		if (!ret) {
			if (++tries < UC120_VDM_TRIES)
				continue;
			dev_info(&uc->spi->dev, "no answer to VDM %04x:%u\n", svid, cmd);
			return -ETIMEDOUT;
		}

		switch (PD_VDO_CMDT(header)) {
		case CMDT_RSP_ACK:
			return 0;
		case CMDT_RSP_NAK:
			dev_info(&uc->spi->dev, "VDM %04x:%u refused\n", svid, cmd);
			return -EOPNOTSUPP;
		}
		if (++busy >= UC120_VDM_BUSY_TRIES)
			return -EBUSY;
		msleep(100);
	}
}

static int uc120_dp_configure(struct uc120 *uc, u32 conf)
{
	struct pd_message ack;
	int ret;

	ret = uc120_vdm(uc, USB_TYPEC_DP_SID, DP_CMD_CONFIGURE, &conf, &ack);
	if (!ret)
		uc->dp_conf = conf;

	return ret;
}

static int uc120_enter_dp(struct uc120 *uc)
{
	/* All four lanes first, then those that leave some to USB 3 */
	static const u8 order[] = {
		DP_PIN_ASSIGN_E, DP_PIN_ASSIGN_D, DP_PIN_ASSIGN_F, DP_PIN_ASSIGN_C,
	};
	const u32 connected = 1;	/* The phone is the video source */
	struct usb_pd_identity *id = &uc->partner_identity;
	struct pd_message ack;
	unsigned int i, n;
	bool found = false;
	u8 pins;
	int ret;

	uc->hpd_pending = false;

	ret = uc120_vdm(uc, USB_SID_PD, CMD_DISCOVER_IDENT, NULL, &ack);
	if (ret)
		return ret;
	id->id_header = le32_to_cpu(ack.payload[1]);
	id->cert_stat = le32_to_cpu(ack.payload[2]);
	id->product = le32_to_cpu(ack.payload[3]);
	for (i = 0; i < ARRAY_SIZE(id->vdo); i++)
		id->vdo[i] = le32_to_cpu(ack.payload[4 + i]);
	if (uc->partner)
		typec_partner_set_identity(uc->partner);
	if (!PD_IDH_MODAL_SUPP(id->id_header))
		return -EOPNOTSUPP;

	ret = uc120_vdm(uc, USB_SID_PD, CMD_DISCOVER_SVID, NULL, &ack);
	if (ret)
		return ret;
	n = pd_header_cnt_le(ack.header);
	for (i = 1; i < n; i++) {
		const u32 svids = le32_to_cpu(ack.payload[i]);

		if (PD_VDO_SVID_SVID0(svids) == USB_TYPEC_DP_SID ||
		    PD_VDO_SVID_SVID1(svids) == USB_TYPEC_DP_SID)
			found = true;
	}
	if (!found)
		return -EOPNOTSUPP;

	ret = uc120_vdm(uc, USB_TYPEC_DP_SID, CMD_DISCOVER_MODES, NULL, &ack);
	if (ret)
		return ret;
	if (pd_header_cnt_le(ack.header) < 2)
		return -EPROTO;
	uc->dp_mode = le32_to_cpu(ack.payload[1]);
	if (!(DP_CAP_CAPABILITY(uc->dp_mode) & DP_CAP_UFP_D))
		return -EOPNOTSUPP;
	/* Not all adapters have them where a plug or a receptacle should */
	pins = DP_CAP_DFP_D_PIN_ASSIGN(uc->dp_mode) | DP_CAP_UFP_D_PIN_ASSIGN(uc->dp_mode);
	for (i = 0; i < ARRAY_SIZE(order); i++)
		if (pins & BIT(order[i]))
			break;
	if (i == ARRAY_SIZE(order))
		return -EOPNOTSUPP;

	ret = uc120_vdm(uc, USB_TYPEC_DP_SID, CMD_ENTER_MODE, NULL, &ack);
	if (ret)
		return ret;
	ret = uc120_vdm(uc, USB_TYPEC_DP_SID, DP_CMD_STATUS_UPDATE, &connected, &ack);
	if (ret)
		return ret;
	uc->dp_status = pd_header_cnt_le(ack.header) > 1 ? le32_to_cpu(ack.payload[1]) : 0;
	if (uc->dp_status & (DP_STATUS_SWITCH_TO_USB | DP_STATUS_EXIT_DP_MODE))
		return -EOPNOTSUPP;

	/* Without a monitor as well: the Attention comes with it */
	ret = uc120_dp_configure(uc, DP_CONF_SET_PIN_ASSIGN(BIT(order[i])) |
				     DP_CONF_SIGNALLING_HBR3 << DP_CONF_SIGNALLING_SHIFT |
				     DP_CONF_UFP_U_AS_UFP_D);
	if (ret)
		return ret;

	uc->state = UC120_DISPLAYPORT;
	dev_info(&uc->spi->dev, "DisplayPort, pin assignment %c, mode %08x, status %08x\n",
		 'A' + order[i], uc->dp_mode, uc->dp_status);
	uc120_set_hpd(uc, (uc->dp_status & DP_STATUS_HPD_STATE) || uc->hpd_pending);

	return 0;
}

/* DisplayPort takes a contract, and the phone as the USB host */
static void uc120_try_dp(struct uc120 *uc)
{
	int ret;

	if (!dp_alt_mode || !uc->dp_vdo || uc->discovering ||
	    uc->state != UC120_CONTRACT || uc->data_role != TYPEC_HOST ||
	    (uc->pwr_role == TYPEC_SINK && uc->contract_ua < 0))
		return;

	/* A dock may swap roles in the middle of it: once is enough */
	uc->discovering = true;
	ret = uc120_enter_dp(uc);
	uc->discovering = false;
	if (ret && ret != -ENODEV)
		dev_info(&uc->spi->dev, "no DisplayPort (%d), partner %08x\n", ret,
			 uc->partner_identity.id_header);
}

static void uc120_leave_dp(struct uc120 *uc)
{
	uc120_set_hpd(uc, false);
	uc->dp_conf = 0;
	uc->dp_mode = 0;
	uc->dp_status = 0;
	uc->hpd_pending = false;
}

static void uc120_dp_attention(struct uc120 *uc, u32 status)
{
	const u32 changed = status ^ uc->dp_status;

	if (changed & ~DP_STATUS_IRQ_HPD)
		dev_info(&uc->spi->dev, "DisplayPort status %08x\n", status);
	uc->dp_status = status;

	if (!uc->dp_conf)
		return;

	if (!(status & DP_STATUS_HPD_STATE) ||
	    (status & (DP_STATUS_SWITCH_TO_USB | DP_STATUS_EXIT_DP_MODE)))
		uc120_set_hpd(uc, false);
	else if (uc->hpd)
		uc120_update_bridge(uc, status & DP_STATUS_IRQ_HPD);
	else if (!uc120_dp_configure(uc, uc->dp_conf))
		uc120_set_hpd(uc, true);
}

static void uc120_handle_vdm(struct uc120 *uc, const struct pd_message *msg)
{
	const u32 header = le32_to_cpu(msg->payload[0]);
	const u16 svid = PD_VDO_VID(header);
	const u8 cmd = PD_VDO_CMD(header);
	u32 vdo[1 + ARRAY_SIZE(uc->identity)];
	unsigned int n = 0;

	if (!PD_VDO_SVDM(header) || PD_VDO_CMDT(header) != CMDT_INIT)
		return;

	if (cmd == CMD_ATTENTION) {
		if (svid == USB_TYPEC_DP_SID && pd_header_cnt_le(msg->header) > 1)
			uc120_dp_attention(uc, le32_to_cpu(msg->payload[1]));
		return;
	}

	/* A dock that is the host looks at the phone before it swaps the roles */
	if (uc->data_role == TYPEC_DEVICE) {
		if (cmd == CMD_DISCOVER_IDENT && svid == USB_SID_PD) {
			n = uc->num_identity;
			memcpy(&vdo[1], uc->identity, n * sizeof(u32));
		} else if (cmd == CMD_DISCOVER_SVID && svid == USB_SID_PD && uc->dp_vdo) {
			vdo[1] = VDO_SVID(USB_TYPEC_DP_SID, 0);
			n = 1;
		} else if (cmd == CMD_DISCOVER_MODES && svid == USB_TYPEC_DP_SID && uc->dp_vdo) {
			vdo[1] = uc->dp_vdo;
			n = 1;
		}
	}

	if (n)
		vdo[0] = VDO(svid, 1, SVDM_VER_1_0, VDO_CMDT(CMDT_RSP_ACK) | cmd);
	else
		vdo[0] = header | VDO_CMDT(CMDT_RSP_NAK);
	uc120_send(uc, PD_DATA_VENDOR_DEF, vdo, 1 + n);
}

/* As the source: 5 V. Returns -ENODEV if the sink is gone or without USB PD. */
static int uc120_offer(struct uc120 *uc)
{
	struct pd_message msg;
	unsigned int tries;
	int ret;

	for (tries = 0; tries < UC120_CAPS_TRIES; tries++) {
		uc->tx_id = 0;
		if (!uc120_send_data(uc, PD_DATA_SOURCE_CAP, uc->source_pdo))
			break;
		if (uc120_gone(uc))
			return -ENODEV;
		msleep(PD_T_SEND_SOURCE_CAP);
		uc120_poll(uc);
	}
	if (tries == UC120_CAPS_TRIES)
		return -ENODEV;

	do {
		ret = uc120_receive(uc, &msg, 500);
		if (ret <= 0)
			return ret ? ret : -ETIMEDOUT;
	} while (!uc120_is_data(&msg, PD_DATA_REQUEST));

	if (rdo_index(le32_to_cpu(msg.payload[0])) != 1) {
		uc120_send_ctrl(uc, PD_CTRL_REJECT);
		return -EPROTO;
	}

	uc120_send_ctrl(uc, PD_CTRL_ACCEPT);
	msleep(PD_T_SRC_TRANSITION);
	uc120_send_ctrl(uc, PD_CTRL_PS_RDY);

	uc->state = UC120_CONTRACT;
	uc->messages = true;
	typec_set_pwr_opmode(uc->port, TYPEC_PWR_MODE_PD);
	dev_info(&uc->spi->dev, "USB PD contract, 5 V to the partner\n");

	return 0;
}

/* As the sink: the 5 V, which are always the first ones */
static void uc120_request(struct uc120 *uc, const struct pd_message *caps)
{
	const u32 pdo = le32_to_cpu(caps->payload[0]);
	const unsigned int ma = min(pdo_fixed_current(pdo), pdo_fixed_current(uc->sink_pdo));
	const u32 rdo = RDO_FIXED(1, ma, ma, RDO_USB_COMM | RDO_NO_SUSPEND);
	struct pd_message msg;
	unsigned int tries;
	int ret = 0;

	uc->partner_pdo = pdo;

	for (tries = 0; tries < UC120_REQUEST_TRIES; tries++) {
		if (uc120_send_data(uc, PD_DATA_REQUEST, rdo))
			return;
		ret = uc120_receive_ctrl(uc, &msg, 100);
		if (ret <= 0 || !uc120_is_ctrl(&msg, PD_CTRL_WAIT))
			break;
		msleep(100);
	}
	if (ret <= 0) {
		dev_info(&uc->spi->dev, "USB PD request %08x not answered (%d)\n", rdo, ret);
		return;
	}
	if (!uc120_is_ctrl(&msg, PD_CTRL_ACCEPT)) {
		dev_info(&uc->spi->dev, "USB PD request %08x not accepted (%04x)\n", rdo,
			 le16_to_cpu(msg.header));
		/* A soft reset wants an answer, or a hard one follows */
		uc120_handle_message(uc, &msg);
		return;
	}
	ret = uc120_wait_ctrl(uc, PD_CTRL_PS_RDY, 600);
	if (ret <= 0) {
		dev_info(&uc->spi->dev, "no power after the USB PD request (%d)\n", ret);
		return;
	}

	uc->contract_ua = ma * 1000;
	if (uc->state < UC120_CONTRACT)
		uc->state = UC120_CONTRACT;
	typec_set_pwr_opmode(uc->port, TYPEC_PWR_MODE_PD);
	uc120_update_current(uc);
	dev_info(&uc->spi->dev, "USB PD contract, 5 V %u mA from the partner (%08x)\n",
		 ma, pdo);

	uc120_try_dp(uc);
}

static void uc120_become_host(struct uc120 *uc)
{
	uc120_update_role(uc, 0, UC120_ROLE_DFP);
	uc120_set_data_role(uc, TYPEC_HOST);
	uc120_update_current(uc);
	dev_info(&uc->spi->dev, "USB host, VBUS from %s\n",
		 uc->pwr_role == TYPEC_SOURCE ? "the phone" : "the partner");
}

static bool uc120_may_swap(struct uc120 *uc)
{
	if (uc->swap_failed && time_before(jiffies, uc->no_swap_until))
		return false;

	return pr_swap && uc->pwr_role == TYPEC_SOURCE && uc->state >= UC120_CONTRACT;
}

/*
 * After the Accept, the partner's or ours: a powered dock takes over VBUS.
 * The phone stays the USB host, VCONN and DisplayPort stay as well.
 */
static void uc120_swap_to_sink(struct uc120 *uc)
{
	int ret;

	uc->swapping = true;
	msleep(PD_T_SRC_TRANSITION);
	uc120_set_vbus(uc, false);
	msleep(150);				/* Down to 0 V */
	uc120_update_role(uc, UC120_ROLE_SOURCE, 0);	/* Rd */
	uc120_update_role(uc, 0, UC120_ROLE_VBUS);
	uc120_set_pwr_role(uc, TYPEC_SINK);
	uc->contract_ua = -1;
	msleep(20);

	ret = uc120_send_ctrl(uc, PD_CTRL_PS_RDY);
	if (!ret)
		ret = uc120_wait_ctrl(uc, PD_CTRL_PS_RDY, 600);
	if (ret > 0) {
		dev_info(&uc->spi->dev, "the partner powers VBUS now\n");
		uc->vbus_until = jiffies + msecs_to_jiffies(1500);
	} else {
		/* Without VBUS the port detaches soon, and starts again */
		dev_info(&uc->spi->dev, "the partner didn't take over VBUS (%d)\n", ret);
		uc->swap_failed = true;
		uc->no_swap_until = jiffies + 30 * HZ;
		uc->vbus_until = jiffies + msecs_to_jiffies(UC120_VBUS_DEBOUNCE_MS);
	}
	uc->vbus_lost = true;
	uc120_update_current(uc);

	/* The FPGA takes the change of the resistors for a detach */
	msleep(20);
	uc120_poll(uc);
	if (uc->event != UC120_EVENT_HARD_RESET)
		uc->event = 0;
	uc->swapping = false;
}

/*
 * A powered dock may attach as a sink and never ask for the swap (ThinkPad
 * USB-C Dock). If it says that it has power of its own, ask it for some.
 */
static void uc120_ask_for_power(struct uc120 *uc)
{
	struct pd_message msg;
	u32 pdo;
	int ret;

	if (!uc120_may_swap(uc) || uc120_send_ctrl(uc, PD_CTRL_GET_SOURCE_CAP))
		return;

	for (;;) {
		ret = uc120_receive(uc, &msg, 100);
		if (ret <= 0 || uc->pwr_role != TYPEC_SOURCE)
			return;
		if (uc120_is_data(&msg, PD_DATA_SOURCE_CAP))
			break;
		if (uc120_is_ctrl(&msg, PD_CTRL_REJECT) ||
		    uc120_is_ctrl(&msg, PD_CTRL_NOT_SUPP))
			return;
		uc120_answer(uc, &msg);
	}

	pdo = le32_to_cpu(msg.payload[0]);
	dev_info(&uc->spi->dev, "the partner can give power: %08x\n", pdo);
	if (!(pdo & PDO_FIXED_EXTPOWER) || uc120_send_ctrl(uc, PD_CTRL_PR_SWAP))
		return;

	ret = uc120_receive_ctrl(uc, &msg, 100);
	if (ret > 0 && uc120_is_ctrl(&msg, PD_CTRL_ACCEPT))
		uc120_swap_to_sink(uc);
	else
		dev_info(&uc->spi->dev, "... but it doesn't (%d)\n", ret);
}

static void uc120_handle_data(struct uc120 *uc, const struct pd_message *msg)
{
	switch (pd_header_type_le(msg->header)) {
	case PD_DATA_SOURCE_CAP:
		if (uc->pwr_role == TYPEC_SINK)
			uc120_request(uc, msg);
		break;
	case PD_DATA_REQUEST:
		if (uc->pwr_role == TYPEC_SOURCE) {
			uc120_send_ctrl(uc, PD_CTRL_ACCEPT);
			msleep(PD_T_SRC_TRANSITION);
			uc120_send_ctrl(uc, PD_CTRL_PS_RDY);
		}
		break;
	case PD_DATA_VENDOR_DEF:
		uc120_handle_vdm(uc, msg);
		break;
	}
}

static void uc120_handle_ctrl(struct uc120 *uc, const struct pd_message *msg)
{
	const unsigned int type = pd_header_type_le(msg->header);

	switch (type) {
	case PD_CTRL_SOFT_RESET:
		uc->tx_id = 0;
		uc120_send_ctrl(uc, PD_CTRL_ACCEPT);
		if (uc->pwr_role == TYPEC_SOURCE)
			uc120_send_data(uc, PD_DATA_SOURCE_CAP, uc->source_pdo);
		break;
	case PD_CTRL_GET_SOURCE_CAP:
		uc120_send_data(uc, PD_DATA_SOURCE_CAP, uc->source_pdo);
		break;
	case PD_CTRL_GET_SINK_CAP:
		uc120_send_data(uc, PD_DATA_SINK_CAP, uc->sink_pdo);
		break;
	case PD_CTRL_DR_SWAP:
		if (uc->data_role == TYPEC_DEVICE) {
			if (!uc120_send_ctrl(uc, PD_CTRL_ACCEPT)) {
				uc120_become_host(uc);
				uc120_try_dp(uc);
			}
			break;
		}
		fallthrough;
	case PD_CTRL_PR_SWAP:
		if (type == PD_CTRL_PR_SWAP && uc120_may_swap(uc)) {
			if (!uc120_send_ctrl(uc, PD_CTRL_ACCEPT))
				uc120_swap_to_sink(uc);
			break;
		}
		fallthrough;
	case PD_CTRL_VCONN_SWAP:
	case PD_CTRL_GOTO_MIN:
		dev_info(&uc->spi->dev, "request %u from the partner refused\n", type);
		uc120_send_ctrl(uc, PD_CTRL_REJECT);
		break;
	}
}

static void uc120_handle_message(struct uc120 *uc, const struct pd_message *msg)
{
	if (pd_header_cnt_le(msg->header))
		uc120_handle_data(uc, msg);
	else
		uc120_handle_ctrl(uc, msg);
}

/* Attach and detach */

static void uc120_cycle_vbus(struct uc120 *uc)
{
	uc120_set_vbus(uc, false);
	msleep(PD_T_SRC_RECOVER);
	uc120_set_vbus(uc, true);
	msleep(PD_T_SRC_TURN_ON);
}

static void uc120_negotiate(struct uc120 *uc)
{
	int ret;

	for (;;) {
		uc120_clear_rx(uc);
		uc->state = UC120_ATTACHED;
		ret = uc120_offer(uc);
		if (ret != -ENODEV || uc->event != UC120_EVENT_HARD_RESET ||
		    uc->hard_resets++ >= UC120_HARD_RESETS)
			break;
		uc->event = 0;
		uc120_cycle_vbus(uc);
	}
	if (ret) {
		if (!uc120_gone(uc))
			dev_info(&uc->spi->dev, "no USB PD contract (%d)\n", ret);
		return;
	}

	uc120_try_dp(uc);
	uc120_ask_for_power(uc);
}

static void uc120_attach(struct uc120 *uc, enum typec_role pwr_role,
			 enum typec_accessory accessory)
{
	uc->state = accessory ? UC120_ACCESSORY : UC120_ATTACHED;
	uc->reverse = uc->event_cc & UC120_CC_REVERSE;
	uc->hard_resets = 0;
	uc->contract_ua = -1;
	uc->vbus_lost = false;
	uc->tx_id = 0;
	uc120_clear_rx(uc);

	dev_info(&uc->spi->dev, "%s attached, CC%u, Rp %u\n",
		 accessory ? "accessory" : pwr_role == TYPEC_SOURCE ? "sink" : "source",
		 uc->reverse ? 2 : 1, uc->rp);

	uc120_update_ctrl(uc, UC120_CTRL_UNATTACHED, 0);
	uc120_set_lanes(uc, UC120_LANES_USB);
	typec_set_orientation(uc->port, uc->reverse ? TYPEC_ORIENTATION_REVERSE :
						      TYPEC_ORIENTATION_NORMAL);
	uc120_set_pwr_role(uc, pwr_role);
	uc120_register_partner(uc, accessory);
}

/* The source keeps sending hard resets instead of making a contract */
static bool uc120_sink_reset_loop(struct uc120 *uc)
{
	return uc->sink_resets >= UC120_SINK_RESETS &&
	       time_before(jiffies, uc->sink_reset + msecs_to_jiffies(UC120_SINK_RESETS_MS));
}

static void uc120_attach_sink(struct uc120 *uc, bool vconn)
{
	uc120_attach(uc, TYPEC_SINK, TYPEC_ACCESSORY_NONE);
	if (vconn)
		uc120_set_vconn(uc, true);
	typec_set_pwr_opmode(uc->port, uc120_opmode(uc->rp));
	uc120_set_data_role(uc, TYPEC_DEVICE);
	uc120_update_current(uc);

	if (!pd || !uc->pd)
		return;

	if (uc120_sink_reset_loop(uc)) {
		dev_info(&uc->spi->dev, "no USB PD with a source that keeps resetting\n");
		return;
	}

	/* The FPGA lets go of the source when this comes at once */
	msleep(UC120_CC_DEBOUNCE_MS);
	/*
	 * It has not acknowledged the messages of the meantime. The source sends
	 * them again, and takes an answer to the old ones for an error.
	 */
	uc120_poll(uc);
	uc120_clear_rx(uc);
	uc120_update_ctrl(uc, 0, UC120_CTRL_PD_EN);
	uc->messages = true;
}

static void uc120_attach_source(struct uc120 *uc)
{
	uc120_attach(uc, TYPEC_SOURCE, TYPEC_ACCESSORY_NONE);
	uc120_update_current(uc);

	/* Not all adapters that need VCONN say so */
	uc120_set_vconn(uc, true);
	msleep(UC120_SUPPLY_ON_MS);
	uc120_set_vbus(uc, true);
	uc120_set_data_role(uc, TYPEC_HOST);
	msleep(UC120_SUPPLY_ON_MS);
	uc120_update_role(uc, UC120_ROLE_VBUS, UC120_ROLE_SOURCE | UC120_ROLE_DFP);

	if (!pd || !uc->pd)
		return;

	uc120_update_ctrl(uc, 0, UC120_CTRL_PD_EN);
	msleep(200);
	uc120_negotiate(uc);
}

static void uc120_detach(struct uc120 *uc)
{
	uc120_leave_dp(uc);
	uc120_set_lanes(uc, UC120_LANES_OFF);
	uc120_update_ctrl(uc, UC120_CTRL_PD_EN, UC120_CTRL_UNATTACHED);
	uc120_set_vbus(uc, false);
	uc120_set_vconn(uc, false);
	uc120_update_role(uc, UC120_ROLE_SOURCE | UC120_ROLE_DFP | UC120_ROLE_VBUS, 0);

	uc->state = UC120_DETACHED;
	uc->messages = false;
	uc->contract_ua = -1;
	uc->partner_pdo = 0;
	uc->vbus_lost = false;
	uc120_clear_rx(uc);

	uc120_unregister_partner(uc);
	uc120_set_data_role(uc, TYPEC_DEVICE);
	uc120_set_pwr_role(uc, TYPEC_SINK);
	typec_set_pwr_opmode(uc->port, TYPEC_PWR_MODE_USB);
	typec_set_orientation(uc->port, TYPEC_ORIENTATION_NONE);
	uc120_update_current(uc);
	dev_info(&uc->spi->dev, "detached\n");
}

static void uc120_hard_reset(struct uc120 *uc)
{
	if (uc->state < UC120_ATTACHED)
		return;

	if (uc->pwr_role == TYPEC_SOURCE) {
		if (uc->state < UC120_CONTRACT)
			return;
		uc120_leave_dp(uc);
		uc120_set_lanes(uc, UC120_LANES_USB);
		uc->hard_resets = 0;
		uc120_cycle_vbus(uc);
		uc120_negotiate(uc);
		return;
	}

	if (time_after(jiffies, uc->sink_reset + msecs_to_jiffies(UC120_SINK_RESETS_MS)))
		uc->sink_resets = 0;
	uc->sink_resets++;
	uc->sink_reset = jiffies;

	/* The source takes VBUS away for a while and starts over */
	uc120_leave_dp(uc);
	uc120_set_lanes(uc, UC120_LANES_USB);
	uc120_update_role(uc, UC120_ROLE_DFP, 0);
	uc120_set_data_role(uc, TYPEC_DEVICE);
	uc->state = UC120_ATTACHED;
	uc->contract_ua = -1;
	uc->tx_id = 0;
	uc120_clear_rx(uc);
	if (uc120_sink_reset_loop(uc)) {
		uc120_update_ctrl(uc, UC120_CTRL_PD_EN, 0);
		uc->messages = false;
	}
	typec_set_pwr_opmode(uc->port, uc120_opmode(uc->rp));
	uc120_update_current(uc);
}

static void uc120_handle_event(struct uc120 *uc)
{
	const int event = uc->event;
	const bool source = event == UC120_STATE_DFP_VBUS || event == UC120_STATE_DFP_CABLE;
	const bool sink = event == UC120_STATE_UFP || event == UC120_STATE_PWR_ACC;

	uc->event = 0;

	switch (event) {
	case 0:
		return;
	case UC120_EVENT_HARD_RESET:
		uc120_hard_reset(uc);
		return;
	case UC120_EVENT_CURRENT:
		if (uc->state == UC120_ATTACHED && uc->pwr_role == TYPEC_SINK)
			typec_set_pwr_opmode(uc->port, uc120_opmode(uc->rp));
		uc120_update_current(uc);
		return;
	}

	/* The detach may have been missed */
	if (uc->state != UC120_DETACHED) {
		if (uc->state >= UC120_ATTACHED &&
		    ((source && uc->pwr_role == TYPEC_SOURCE) ||
		     (sink && uc->pwr_role == TYPEC_SINK)))
			return;
		uc120_detach(uc);
	}

	switch (event) {
	case UC120_STATE_DFP_VBUS:
	case UC120_STATE_DFP_CABLE:
		uc120_attach_source(uc);
		break;
	case UC120_STATE_UFP:
	case UC120_STATE_PWR_ACC:
		uc120_attach_sink(uc, event == UC120_STATE_PWR_ACC);
		break;
	case UC120_STATE_AUDIO:
		uc120_attach(uc, TYPEC_SINK, TYPEC_ACCESSORY_AUDIO);
		break;
	case UC120_STATE_DEBUG:
		uc120_attach(uc, TYPEC_SINK, TYPEC_ACCESSORY_DEBUG);
		break;
	}
}

/*
 * The FPGA can't see VBUS. Tell it when somebody else powers it, which it
 * waits for before it attaches to a source, and take its loss for a detach.
 */
static void uc120_update_vbus(struct uc120 *uc)
{
	struct power_supply *psy = uc120_get_psy(uc);
	union power_supply_propval val = { };

	/* Our own VBUS is not a charger */
	if (!psy || uc->vbus_on ||
	    power_supply_get_property(psy, POWER_SUPPLY_PROP_PRESENT, &val))
		return;

	if (val.intval) {
		uc->vbus_lost = false;
		uc120_update_role(uc, 0, UC120_ROLE_VBUS);
		return;
	}
	if (!(uc->role & UC120_ROLE_VBUS))
		return;

	/* The detection of the charger takes it away for a moment */
	if (!uc->vbus_lost) {
		uc->vbus_lost = true;
		uc->vbus_until = jiffies + msecs_to_jiffies(UC120_VBUS_DEBOUNCE_MS);
	}
	if (time_before(jiffies, uc->vbus_until))
		return;

	uc->vbus_lost = false;
	uc120_update_role(uc, UC120_ROLE_VBUS, 0);
	if (uc->state != UC120_DETACHED)
		uc->event = UC120_STATE_DETACH_A;
}

/* The CC thresholds: registers 18 to 27, in the order of the file */
static const u8 uc120_cal_regs[] = { 18, 19, 20, 21, 26, 22, 23, 24, 25, 27 };

static void uc120_load_calibration(struct uc120 *uc)
{
	/* Those of a phone without a calibration file */
	static const u8 nominal[] = { 0x0d, 0x7d, 0x32, 0x5f, 0x9e,
				      0x0d, 0x7d, 0x32, 0x5f, 0x9e };
	const struct firmware *fw;
	int ret;

	BUILD_BUG_ON(sizeof(nominal) != sizeof(uc->cal));
	BUILD_BUG_ON(sizeof(uc120_cal_regs) != sizeof(uc->cal));

	memcpy(uc->cal, nominal, sizeof(uc->cal));

	ret = request_firmware_direct(&fw, UC120_FW_NAME, &uc->spi->dev);
	if (ret) {
		dev_info(&uc->spi->dev, "no %s (%d), nominal thresholds\n",
			 UC120_FW_NAME, ret);
		return;
	}

	if (fw->size == 8) {
		/* Registers 18 to 25 */
		memcpy(uc->cal, fw->data, 4);
		memcpy(uc->cal + 5, fw->data + 4, 4);
	} else if (fw->size > 8 && fw->data[0] == 0x02) {
		memcpy(uc->cal, fw->data + 1, min(fw->size - 1, sizeof(uc->cal)));
	} else {
		dev_err(&uc->spi->dev, "unrecognized cal size %zu\n", fw->size);
	}
	release_firmware(fw);
}

static int uc120_hw_init(struct uc120 *uc)
{
	unsigned int i;
	u8 role;
	int ret;

	/* Ice5Lp2k D0: cached Register4 |= 6, Register5 = 0x88, Register13 = (x & 0xFC) | 2. */
	uc120_write(uc, UC120_REG_CTRL, UC120_CTRL_INIT);
	uc120_write(uc, UC120_REG_ROLE, UC120_ROLE_RESET | UC120_ROLE_INIT);
	uc120_write(uc, UC120_REG_13, UC120_REG_13_INIT);
	for (i = 0; i < ARRAY_SIZE(uc120_cal_regs); i++)
		uc120_write(uc, uc120_cal_regs[i], uc->cal[i]);

	uc120_write(uc, UC120_REG_INT, 0xff);
	uc120_write(uc, UC120_REG_INT_MASK, 0xff);
	uc->ctrl = UC120_CTRL_INIT | UC120_CTRL_IRQ_EN;
	uc120_write(uc, UC120_REG_CTRL, uc->ctrl);
	uc->role = UC120_ROLE_INIT;
	uc120_write(uc, UC120_REG_ROLE, uc->role);

	ret = uc120_read(uc, UC120_REG_ROLE, &role);
	if (ret)
		return ret;
	if ((role & UC120_ROLE_READBACK) != UC120_ROLE_INIT) {
		dev_err(&uc->spi->dev, "no answer, register 5 is 0x%02x\n", role);
		return -ENODEV;
	}

	return 0;
}

/*
 * After a crash with a dock attached the FPGA may answer with zeros only.
 * Stop its clock for a moment, send it a long frame, then try again.
 */
static void uc120_start(struct uc120 *uc)
{
	if (uc->starts++) {
		clk_disable_unprepare(uc->xtal);
		msleep(100);
		if (clk_prepare_enable(uc->xtal))
			dev_err(&uc->spi->dev, "no clock\n");
		msleep(50);
		memset(uc->tx_buf, 0, UC120_SPI_MAX_LEN);
		uc120_spi(uc, UC120_SPI_MAX_LEN);
	}

	uc->ready = !uc120_hw_init(uc);
	if (!uc->ready && uc->starts == UC120_MAX_STARTS)
		dev_err(&uc->spi->dev, "gave up: it may take 10 seconds without the battery\n");
}

static bool uc120_irq_still_low(struct uc120 *uc)
{
	bool high;

	return !irq_get_irqchip_state(uc->spi->irq, IRQCHIP_STATE_LINE_LEVEL, &high) &&
	       !high;
}

static void uc120_work(struct work_struct *work)
{
	struct uc120 *uc = container_of(work, struct uc120, work.work);
	struct device *dev = &uc->spi->dev;
	unsigned int delay = 0, tries = 0;
	struct pd_message msg;

	mutex_lock(&uc->lock);

	if (!uc->ready) {
		if (uc->starts < UC120_MAX_STARTS)
			uc120_start(uc);
		if (!uc->ready) {
			if (uc->starts < UC120_MAX_STARTS)
				delay = 2000;
			goto out;
		}
	}

	uc120_update_vbus(uc);
	/* The interrupt is an edge: the line has to be high at the end */
	do {
		uc120_poll(uc);
		while (!uc->stopping && (uc->event || uc->rx_head != uc->rx_tail)) {
			uc120_handle_event(uc);
			if (!uc->messages)
				uc120_clear_rx(uc);
			else if (uc->rx_head != uc->rx_tail &&
				 uc120_receive(uc, &msg, 0) > 0)
				uc120_handle_message(uc, &msg);
			uc120_poll(uc);
		}
	} while (!uc->stopping && ++tries < 4 && uc120_irq_still_low(uc));

	/* The detach made the FPGA forget about VBUS */
	if (uc->state == UC120_DETACHED)
		uc120_update_vbus(uc);
	/*
	 * Without a cable the controller has no session to keep and no
	 * bandwidth to ask for. A debug accessory may still be a host.
	 */
	if (uc->state < UC120_ATTACHED && uc120_get_psy(uc))
		uc120_set_usb_role(uc, uc->role & UC120_ROLE_VBUS ?
				   USB_ROLE_DEVICE : USB_ROLE_NONE);
	uc120_update_current(uc);
	if (uc->bridge_pending)
		uc120_update_bridge(uc, false);

	if (uc->vbus_lost)
		delay = 100;
	else if (uc->state != UC120_DETACHED)
		delay = UC120_POLL_MS;

out:
	if (delay && !uc->stopping)
		queue_delayed_work(uc->wq, &uc->work, msecs_to_jiffies(delay));
	if (uc->vbus_lost)
		pm_stay_awake(dev);
	else
		pm_relax(dev);
	mutex_unlock(&uc->lock);
}

static irqreturn_t uc120_irq(int irq, void *data)
{
	struct uc120 *uc = data;

	/* A partner doesn't wait for an answer until after the suspend */
	pm_stay_awake(&uc->spi->dev);
	mod_delayed_work(uc->wq, &uc->work, 0);

	return IRQ_HANDLED;
}

static int uc120_psy_notifier(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	struct uc120 *uc = container_of(nb, struct uc120, psy_nb);
	struct power_supply *psy = data;

	if (event != PSY_EVENT_PROP_CHANGED || !psy || !psy->desc ||
	    !psy->desc->name || !uc->usb_psy_name ||
	    strcmp(psy->desc->name, uc->usb_psy_name))
		return NOTIFY_DONE;

	mod_delayed_work(uc->wq, &uc->work, 0);

	return NOTIFY_OK;
}

static int uc120_show(struct seq_file *s, void *data)
{
	struct uc120 *uc = s->private;
	unsigned int reg;
	u8 val;

	mutex_lock(&uc->lock);
	seq_printf(s, "state: %s\n", uc->ready ? uc120_state_names[uc->state] : "no answer");
	seq_printf(s, "port: CC%u, Rp %u, %s, %s\n", uc->reverse ? 2 : 1, uc->rp,
		   uc->pwr_role == TYPEC_SOURCE ? "source" : "sink",
		   uc->data_role == TYPEC_HOST ? "host" : "device");
	seq_printf(s, "supplies: VBUS %s, VCONN %s\n",
		   uc->vbus_on ? "ours" : uc->role & UC120_ROLE_VBUS ? "theirs" : "off",
		   uc->vconn_on ? "on" : "off");
	seq_printf(s, "charger: %d uA, contract %d uA, offer %08x\n", uc->current_ua,
		   uc->contract_ua, uc->partner_pdo);
	seq_printf(s, "partner: %08x %08x %08x\n", uc->partner_identity.id_header,
		   uc->partner_identity.cert_stat, uc->partner_identity.product);
	seq_printf(s, "displayport: mode %08x, status %08x, configuration %08x, HPD %s\n",
		   uc->dp_mode, uc->dp_status, uc->dp_conf, uc->hpd ? "high" : "low");
	seq_puts(s, "registers:");
	for (reg = 0; reg < UC120_NUM_REGS; reg++) {
		/* These two change with it */
		if (reg == UC120_REG_INT || reg == UC120_REG_RX_FIFO ||
		    uc120_read(uc, reg, &val))
			seq_puts(s, " --");
		else
			seq_printf(s, " %02x", val);
	}
	seq_puts(s, "\n");
	mutex_unlock(&uc->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(uc120);

/* What the phone says about itself */
static int uc120_get_caps(struct uc120 *uc, struct fwnode_handle *connector)
{
	struct fwnode_handle *altmodes, *dp;
	int ret;

	uc->pd = !fwnode_property_read_bool(connector, "pd-disable");
	if (!uc->pd)
		return 0;

	ret = fwnode_property_read_u32_array(connector, "source-pdos", &uc->source_pdo, 1);
	if (!ret)
		ret = fwnode_property_read_u32_array(connector, "sink-pdos", &uc->sink_pdo, 1);
	if (ret)
		return ret;

	ret = fwnode_property_count_u32(connector, "sink-vdos-v1");
	if (ret > 0) {
		uc->num_identity = min_t(unsigned int, ret, ARRAY_SIZE(uc->identity));
		fwnode_property_read_u32_array(connector, "sink-vdos-v1", uc->identity,
					       uc->num_identity);
	}

	altmodes = fwnode_get_named_child_node(connector, "altmodes");
	dp = fwnode_get_named_child_node(altmodes, "displayport");
	fwnode_property_read_u32(dp, "vdo", &uc->dp_vdo);
	fwnode_handle_put(dp);
	fwnode_handle_put(altmodes);

	return 0;
}

static struct regulator *uc120_get_supply(struct device *dev, const char *name)
{
	struct regulator *reg = devm_regulator_get_optional(dev, name);

	return reg == ERR_PTR(-ENODEV) ? NULL : reg;
}

static void uc120_put_connector(void *data)
{
	fwnode_handle_put(data);
}

static void uc120_put_clock(void *data)
{
	clk_disable_unprepare(data);
}

static void uc120_put_role_switch(void *data)
{
	usb_role_switch_put(data);
}

static void uc120_put_wq(void *data)
{
	destroy_workqueue(data);
}

static void uc120_unreg_psy_notifier(void *data)
{
	power_supply_unreg_notifier(data);
}

static void uc120_stop(struct uc120 *uc)
{
	uc->stopping = true;
	disable_delayed_work_sync(&uc->work);
	pm_relax(&uc->spi->dev);
}

static int uc120_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct uc120 *uc;
	int ret;

	if (!spi->irq)
		return dev_err_probe(dev, -EINVAL, "UC120 IRQ missing\n");

	uc = devm_kzalloc(dev, sizeof(*uc), GFP_KERNEL);
	if (!uc)
		return -ENOMEM;
	uc->tx_buf = devm_kzalloc(dev, UC120_SPI_MAX_LEN, GFP_KERNEL);
	uc->rx_buf = devm_kzalloc(dev, UC120_SPI_MAX_LEN, GFP_KERNEL);
	if (!uc->tx_buf || !uc->rx_buf)
		return -ENOMEM;

	uc->spi = spi;
	uc->contract_ua = -1;
	uc->pwr_role = TYPEC_SINK;
	uc->data_role = TYPEC_DEVICE;
	/* What the controller starts with */
	uc->usb_role = USB_ROLE_DEVICE;
	mutex_init(&uc->lock);
	INIT_DELAYED_WORK(&uc->work, uc120_work);
	spi_set_drvdata(spi, uc);

	uc->connector = device_get_named_child_node(dev, "connector");
	if (!uc->connector)
		return -ENODEV;
	ret = devm_add_action_or_reset(dev, uc120_put_connector, uc->connector);
	if (ret)
		return ret;
	/* It never becomes a device that the others could wait for */
	fw_devlink_purge_absent_suppliers(uc->connector);
	ret = uc120_get_caps(uc, uc->connector);
	if (ret)
		return dev_err_probe(dev, ret, "no power capabilities\n");
	device_property_read_string(dev, "usb-psy-name", &uc->usb_psy_name);

	uc->orient_gpio = devm_gpiod_get_optional(dev, "orientation", GPIOD_OUT_LOW);
	if (IS_ERR(uc->orient_gpio))
		return PTR_ERR(uc->orient_gpio);
	uc->amsel_gpio = devm_gpiod_get_optional(dev, "amsel", GPIOD_OUT_HIGH);
	if (IS_ERR(uc->amsel_gpio))
		return PTR_ERR(uc->amsel_gpio);
	uc->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(uc->enable_gpio))
		return PTR_ERR(uc->enable_gpio);

	uc->vbus = uc120_get_supply(dev, "vbus");
	if (IS_ERR(uc->vbus))
		return PTR_ERR(uc->vbus);
	uc->vconn = uc120_get_supply(dev, "vconn");
	if (IS_ERR(uc->vconn))
		return PTR_ERR(uc->vconn);

	uc->xtal = devm_clk_get_optional(dev, "xtal");
	if (IS_ERR(uc->xtal))
		return dev_err_probe(dev, PTR_ERR(uc->xtal), "no clock\n");
	ret = clk_prepare_enable(uc->xtal);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, uc120_put_clock, uc->xtal);
	if (ret)
		return ret;

	uc->role_sw = fwnode_usb_role_switch_get(uc->connector);
	if (IS_ERR(uc->role_sw))
		return PTR_ERR(uc->role_sw);
	ret = devm_add_action_or_reset(dev, uc120_put_role_switch, uc->role_sw);
	if (ret)
		return ret;

	uc->wq = alloc_ordered_workqueue("uc120", WQ_FREEZABLE | WQ_HIGHPRI);
	if (!uc->wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, uc120_put_wq, uc->wq);
	if (ret)
		return ret;

	uc120_load_calibration(uc);

	ret = typec_get_fw_cap(&uc->cap, uc->connector);
	if (ret)
		return ret;
	uc->cap.revision = USB_TYPEC_REV_1_2;
	uc->cap.pd_revision = uc->pd ? 0x0200 : 0;
	uc->cap.accessory[0] = TYPEC_ACCESSORY_AUDIO;
	uc->cap.accessory[1] = TYPEC_ACCESSORY_DEBUG;
	uc->cap.orientation_aware = true;
	uc->cap.driver_data = uc;
	/* The class would wait for the bridge, which charging doesn't need */
	uc->cap.fwnode = NULL;
	uc->port = typec_register_port(dev, &uc->cap);
	if (IS_ERR(uc->port))
		return PTR_ERR(uc->port);

	device_init_wakeup(dev, true);

	/* Before the FPGA is told to use it, or its first edge is lost */
	ret = devm_request_irq(dev, spi->irq, uc120_irq, 0, "uc120", uc);
	if (ret)
		goto err_port;
	dev_pm_set_wake_irq(dev, spi->irq);

	uc->psy_nb.notifier_call = uc120_psy_notifier;
	ret = power_supply_reg_notifier(&uc->psy_nb);
	if (ret)
		goto err_wake;
	ret = devm_add_action_or_reset(dev, uc120_unreg_psy_notifier, &uc->psy_nb);
	if (ret)
		goto err_wake;

	uc->debugfs = debugfs_create_file("uc120", 0444, NULL, uc, &uc120_fops);

	/* The rest is up to the work */
	queue_delayed_work(uc->wq, &uc->work, 0);

	return 0;

err_wake:
	dev_pm_clear_wake_irq(dev);
	devm_free_irq(dev, spi->irq, uc);
err_port:
	uc120_stop(uc);
	device_init_wakeup(dev, false);
	typec_unregister_port(uc->port);
	return ret;
}

static void uc120_remove(struct spi_device *spi)
{
	struct uc120 *uc = spi_get_drvdata(spi);

	uc120_stop(uc);
	debugfs_remove(uc->debugfs);

	mutex_lock(&uc->lock);
	if (uc->state != UC120_DETACHED)
		uc120_detach(uc);
	uc120_update_ctrl(uc, UC120_CTRL_IRQ_EN, 0);
	mutex_unlock(&uc->lock);

	dev_pm_clear_wake_irq(&spi->dev);
	device_init_wakeup(&spi->dev, false);
	typec_unregister_port(uc->port);
	typec_mux_put(uc->dp_mux);
	if (uc->usb_psy)
		power_supply_put(uc->usb_psy);
}

/*
 * The FPGA and the boost regulators stay on through a reset: nobody would
 * answer the messages, and 5 V on the port are nothing for the bootloader.
 */
static void uc120_shutdown(struct spi_device *spi)
{
	struct uc120 *uc = spi_get_drvdata(spi);

	uc120_stop(uc);

	mutex_lock(&uc->lock);
	uc120_update_ctrl(uc, UC120_CTRL_PD_EN | UC120_CTRL_IRQ_EN, 0);
	uc120_supply(uc, uc->vbus, &uc->vbus_on, false);
	uc120_supply(uc, uc->vconn, &uc->vconn_on, false);
	mutex_unlock(&uc->lock);
}

static const struct of_device_id uc120_of_match[] = {
	{ .compatible = "lattice,uc120" },
	{ }
};
MODULE_DEVICE_TABLE(of, uc120_of_match);

static struct spi_driver uc120_driver = {
	.probe = uc120_probe,
	.remove = uc120_remove,
	.shutdown = uc120_shutdown,
	.driver = {
		.name = "uc120",
		.of_match_table = uc120_of_match,
	},
};
module_spi_driver(uc120_driver);

MODULE_DESCRIPTION("Lattice UC120 USB Type-C CC and PD PHY");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(UC120_FW_NAME);
