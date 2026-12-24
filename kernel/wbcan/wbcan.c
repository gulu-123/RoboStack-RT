// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
#include <linux/can/can-ml.h>
#include <linux/can/error.h>
#include <linux/can/skb.h>
#include <linux/debugfs.h>
#include <linux/hrtimer.h>
#include <linux/if_arp.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/seq_file.h>
#include <linux/version.h>
#include <net/rtnetlink.h>

#define MAX_PENDING 256

enum control {
	ENABLE, FILTER, DROP_PPM, DROP_N, CORRUPT_N, BYTE_IDX, BIT_MASK,
	DELAY_US, JITTER_US, TX_PAUSE, BUS_OFF, RESET, N_CONTROLS
};

static const struct {
	const char *name;
	u32 limit;
} controls[N_CONTROLS] = {
	[ENABLE] = { "enable", 1 },
	[FILTER] = { "filter_can_id", CAN_SFF_MASK },
	[DROP_PPM] = { "drop_prob_ppm", 1000000 },
	[DROP_N] = { "drop_next_n", U32_MAX },
	[CORRUPT_N] = { "corrupt_next_n", U32_MAX },
	[BYTE_IDX] = { "corrupt_byte_idx", CANFD_MAX_DLEN - 1 },
	[BIT_MASK] = { "corrupt_bit_mask", U8_MAX },
	[DELAY_US] = { "delay_us", 500000 },
	[JITTER_US] = { "jitter_us", 100000 },
	[TX_PAUSE] = { "tx_pause", 1 },
	[BUS_OFF] = { "inject_bus_off", 1 },
	[RESET] = { "reset", 1 },
};

struct counters {
	u64 tx_frames, rx_frames, dropped_frames, corrupted_frames;
	u64 delayed_frames, queue_overflows, bus_off_events;
};

struct knob {
	struct net_device *dev;
	enum control id;
};

struct wbcan_priv {
	struct can_ml_priv ml;
	struct hrtimer delay_timer;
	struct sk_buff_head pending; /* lock also serializes controls and counters */
	bool running;
	u32 value[N_CONTROLS];
	struct counters stats;
	struct dentry *dir;
	struct knob knobs[N_CONTROLS];
};

static struct dentry *root;

static void deliver(struct wbcan_priv *priv, struct sk_buff *skb)
{
	skb->tstamp = 0;
	skb->pkt_type = PACKET_BROADCAST;
	skb->ip_summed = CHECKSUM_UNNECESSARY;
	skb_reset_mac_header(skb);
	if (netif_rx(skb) == NET_RX_SUCCESS)
		priv->stats.rx_frames++;
	else
		priv->stats.dropped_frames++;
}

static enum hrtimer_restart wbcan_delay_timer_cb(struct hrtimer *timer)
{
	struct wbcan_priv *priv = container_of(timer, struct wbcan_priv, delay_timer);
	struct sk_buff_head *q = &priv->pending;
	struct sk_buff *skb;
	enum hrtimer_restart ret = HRTIMER_NORESTART;

	spin_lock_bh(&q->lock);
	while (priv->running && (skb = skb_peek(q))) {
		if (ktime_after(skb->tstamp, ktime_get())) {
			hrtimer_set_expires(timer, skb->tstamp);
			ret = HRTIMER_RESTART;
			break;
		}
		deliver(priv, __skb_dequeue(q));
	}
	spin_unlock_bh(&q->lock);
	return ret;
}

/* Jitter can change deadline order. Preserve FIFO for equal deadlines. */
static void enqueue(struct wbcan_priv *priv, struct sk_buff *skb, u32 us)
{
	struct sk_buff_head *q = &priv->pending;
	struct sk_buff *pos;

	skb->tstamp = ktime_add_us(ktime_get(), us);
	skb_queue_reverse_walk(q, pos) {
		if (!ktime_after(pos->tstamp, skb->tstamp)) {
			__skb_queue_after(q, pos, skb);
			return;
		}
	}
	__skb_queue_head(q, skb);
	hrtimer_start(&priv->delay_timer, ns_to_ktime((u64)us * NSEC_PER_USEC),
		      HRTIMER_MODE_REL_SOFT);
}

static netdev_tx_t wbcan_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct wbcan_priv *priv = netdev_priv(dev);
	struct canfd_frame *frame;
	u32 *v = priv->value;
	int delay = 0;

	if (can_dropped_invalid_skb(dev, skb))
		return NETDEV_TX_OK;
	skb_tx_timestamp(skb);

	spin_lock_bh(&priv->pending.lock);
	priv->stats.tx_frames++;
	if (!priv->running)
		goto drop;
	if (skb->pkt_type != PACKET_LOOPBACK) {
		consume_skb(skb);
		goto out;
	}

	frame = (struct canfd_frame *)skb->data;
	if (v[ENABLE] && (!v[FILTER] || frame->can_id == v[FILTER])) {
		if (v[DROP_N]) {
			v[DROP_N]--;
			goto drop;
		}
		if (v[DROP_PPM] && get_random_u32_below(1000000) < v[DROP_PPM])
			goto drop;
		if (v[CORRUPT_N] && v[BYTE_IDX] < can_skb_get_data_len(skb)) {
			if (skb_ensure_writable(skb, skb->len))
				goto drop;
			frame = (struct canfd_frame *)skb->data;
			frame->data[v[BYTE_IDX]] ^= v[BIT_MASK];
			v[CORRUPT_N]--;
			priv->stats.corrupted_frames++;
		}
		delay = v[DELAY_US];
		if (v[JITTER_US])
			delay += (int)get_random_u32_below(2 * v[JITTER_US] + 1)
				 - (int)v[JITTER_US];
	}
	if (delay > 0 && priv->pending.qlen >= MAX_PENDING) {
		priv->stats.queue_overflows++;
		goto drop;
	}

	/* Kernel helper calls can_skb_set_owner before consuming the TX skb. */
	skb = can_create_echo_skb(skb);
	if (!skb)
		goto drop;
	if (delay > 0) {
		enqueue(priv, skb, delay);
		priv->stats.delayed_frames++;
	} else {
		deliver(priv, skb);
	}
	goto out;
drop:
	priv->stats.dropped_frames++;
	kfree_skb(skb);
out:
	spin_unlock_bh(&priv->pending.lock);
	return NETDEV_TX_OK;
}

static void reset_faults(struct wbcan_priv *priv)
{
	memset(priv->value, 0, sizeof(priv->value));
	priv->value[BIT_MASK] = 1;
	memset(&priv->stats, 0, sizeof(priv->stats));
	__skb_queue_purge(&priv->pending);
}

static int control_get(void *data, u64 *value)
{
	struct knob *knob = data;
	struct wbcan_priv *priv = netdev_priv(knob->dev);

	spin_lock_bh(&priv->pending.lock);
	*value = priv->value[knob->id];
	spin_unlock_bh(&priv->pending.lock);
	return 0;
}

static int control_set(void *data, u64 value)
{
	struct knob *knob = data;
	struct net_device *dev = knob->dev;
	struct wbcan_priv *priv = netdev_priv(dev);
	enum control id = knob->id;
	struct can_frame *cf;
	struct sk_buff *skb;
	int err = 0;

	if (value > controls[id].limit || (id >= BUS_OFF && value != 1))
		return -EINVAL;

	spin_lock_bh(&priv->pending.lock);
	if (!priv->running) {
		err = -ENETDOWN;
	} else if (id == BUS_OFF) {
		skb = alloc_can_err_skb(dev, &cf);
		if (!skb) {
			err = -ENOMEM;
		} else {
			cf->can_id |= CAN_ERR_BUSOFF;
			priv->stats.bus_off_events++;
			deliver(priv, skb);
		}
	} else if (id == RESET) {
		reset_faults(priv);
		netif_wake_queue(dev);
	} else {
		priv->value[id] = value;
		if (id == TX_PAUSE) {
			if (value)
				netif_stop_queue(dev);
			else
				netif_wake_queue(dev);
		}
	}
	spin_unlock_bh(&priv->pending.lock);
	return err;
}
DEFINE_DEBUGFS_ATTRIBUTE(control_fops, control_get, control_set, "%llu\n");

static int stats_show(struct seq_file *m, void *unused)
{
	struct wbcan_priv *priv = m->private;
	struct counters s;

	spin_lock_bh(&priv->pending.lock);
	s = priv->stats;
	spin_unlock_bh(&priv->pending.lock);
	seq_printf(m, "tx_frames %llu\nrx_frames %llu\ndropped_frames %llu\n",
		   s.tx_frames, s.rx_frames, s.dropped_frames);
	seq_printf(m, "corrupted_frames %llu\ndelayed_frames %llu\n",
		   s.corrupted_frames, s.delayed_frames);
	seq_printf(m, "queue_overflows %llu\nbus_off_events %llu\n",
		   s.queue_overflows, s.bus_off_events);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(stats);

static int wbcan_open(struct net_device *dev)
{
	struct wbcan_priv *priv = netdev_priv(dev);
	unsigned int i;

	priv->dir = debugfs_create_dir(dev->name, root);
	if (IS_ERR(priv->dir))
		return PTR_ERR(priv->dir);
	for (i = 0; i < N_CONTROLS; ++i) {
		priv->knobs[i] = (struct knob){ dev, i };
		debugfs_create_file(controls[i].name, i >= BUS_OFF ? 0200 : 0600,
				    priv->dir, &priv->knobs[i], &control_fops);
	}
	debugfs_create_file("stats", 0400, priv->dir, priv, &stats_fops);
	spin_lock_bh(&priv->pending.lock);
	reset_faults(priv);
	priv->running = true;
	netif_start_queue(dev);
	spin_unlock_bh(&priv->pending.lock);
	return 0;
}

static int wbcan_stop(struct net_device *dev)
{
	struct wbcan_priv *priv = netdev_priv(dev);

	spin_lock_bh(&priv->pending.lock);
	priv->running = false;
	priv->value[TX_PAUSE] = 0;
	netif_stop_queue(dev);
	spin_unlock_bh(&priv->pending.lock);
	hrtimer_cancel(&priv->delay_timer);
	skb_queue_purge(&priv->pending);
	debugfs_remove_recursive(priv->dir);
	return 0;
}

static int wbcan_mtu(struct net_device *dev, int mtu)
{
	if (netif_running(dev))
		return -EBUSY;
	if (mtu != CAN_MTU && mtu != CANFD_MTU)
		return -EINVAL;
	WRITE_ONCE(dev->mtu, mtu);
#ifdef CAN_CAP_FD
	can_set_cap(dev, CAN_CAP_CC | (mtu == CANFD_MTU ? CAN_CAP_FD : 0));
#endif
	return 0;
}

static const struct net_device_ops wbcan_ops = {
	.ndo_open = wbcan_open,
	.ndo_stop = wbcan_stop,
	.ndo_start_xmit = wbcan_xmit,
	.ndo_change_mtu = wbcan_mtu,
};

static void wbcan_setup(struct net_device *dev)
{
	struct wbcan_priv *priv = netdev_priv(dev);

	dev->type = ARPHRD_CAN;
	dev->flags = IFF_NOARP | IFF_ECHO;
	dev->tx_queue_len = 64;
	dev->mtu = CANFD_MTU;
	dev->min_mtu = CAN_MTU;
	dev->max_mtu = CANFD_MTU;
	dev->netdev_ops = &wbcan_ops;
	dev->needs_free_netdev = true;
	can_set_ml_priv(dev, &priv->ml);
#ifdef CAN_CAP_FD
	can_set_cap(dev, CAN_CAP_CC | CAN_CAP_FD);
#endif
	skb_queue_head_init(&priv->pending);
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 15, 0)
	hrtimer_setup(&priv->delay_timer, wbcan_delay_timer_cb, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
#else
	hrtimer_init(&priv->delay_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL_SOFT);
	priv->delay_timer.function = wbcan_delay_timer_cb;
#endif
}

static struct rtnl_link_ops wbcan_link_ops = {
	.kind = "wbcan",
	.priv_size = sizeof(struct wbcan_priv),
	.setup = wbcan_setup,
	.dellink = unregister_netdevice_queue,
};

static int __init wbcan_init(void)
{
	int err;

	root = debugfs_create_dir("wbcan", NULL);
	if (IS_ERR(root))
		return PTR_ERR(root);
	err = rtnl_link_register(&wbcan_link_ops);
	if (err)
		debugfs_remove_recursive(root);
	return err;
}

static void __exit wbcan_exit(void)
{
	rtnl_link_unregister(&wbcan_link_ops);
	debugfs_remove_recursive(root);
}

module_init(wbcan_init);
module_exit(wbcan_exit);
MODULE_ALIAS_RTNL_LINK("wbcan");
MODULE_LICENSE("Dual BSD/GPL");
MODULE_DESCRIPTION("Virtual CAN FD with bounded debugfs fault injection");
