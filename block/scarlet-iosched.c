// SPDX-License-Identifier: GPL-2.0
/*
 * Scarlet I/O scheduler
 *
 * Hybrid of mq-deadline and Kyber for single hw queue flash storage.
 *
 * From mq-deadline (Jens Axboe, Damien Le Moal, Bart Van Assche):
 *   per direction FIFO + sector sorted rb tree, read preference with a write
 *   starvation limit, batched sequential dispatch, front merges.
 *
 * From Kyber (Omar Sandoval):
 *   throttle async requests at tag allocation time (->limit_depth) so
 *   background writeback can not fill the whole queue, and self tune that
 *   limit from measured read latency through the blk-stat callback.
 *
 * Every 100ms window with reads, mean read completion latency is compared to
 * read_lat_nsec. Above target the async share of the tag space is halved,
 * below half of target it grows by SCARLET_PCT_STEP. Sync I/O (reads and sync
 * writes) is never throttled.
 */
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/blkdev.h>
#include <linux/blk-mq.h>
#include <linux/elevator.h>
#include <linux/module.h>
#include <linux/sbitmap.h>
#include <linux/rbtree.h>

#include "blk.h"
#include "blk-mq.h"
#include "blk-mq-sched.h"
#include "blk-stat.h"

#define SCARLET_WINDOW_MSECS	100
#define SCARLET_PCT_STEP	10
#define SCARLET_PCT_FLOOR	5	/* hard floor, tunable min is above it */

static const int read_expire = HZ / 4;		/* max time before a read is submitted */
static const int write_expire = 3 * HZ;		/* soft limit for writes */
static const int writes_starved = 2;		/* max times reads can starve a write */
static const int fifo_batch = 16;		/* sequential requests per batch */
static const u64 read_lat_nsec = 2000000ULL;	/* 2ms read latency target */
static const int async_min_pct = 10;
static const int async_max_pct = 100;

struct scarlet_data {
	struct request_queue *q;

	/*
	 * requests are present on both sort_list and fifo_list
	 */
	struct rb_root sort_list[2];
	struct list_head fifo_list[2];

	/* next in sort order. read, write or both are NULL */
	struct request *next_rq[2];
	unsigned int batching;		/* number of sequential requests made */
	unsigned int starved;		/* times reads have starved writes */

	/* settings that change how the i/o scheduler behaves */
	int fifo_expire[2];
	int fifo_batch;
	int writes_starved;
	int front_merges;

	/* Kyber-like adaptive async throttling */
	struct blk_stat_callback *cb;
	u64 read_lat_nsec;
	int async_min_pct;
	int async_max_pct;
	unsigned int async_pct;		/* current share for async requests */
	unsigned int async_depth;	/* per sbitmap word depth */
	unsigned int shift;		/* sbitmap word shift */

	spinlock_t lock;
	spinlock_t zone_lock;
	struct list_head dispatch;
};

static inline struct rb_root *
scarlet_rb_root(struct scarlet_data *sd, struct request *rq)
{
	return &sd->sort_list[rq_data_dir(rq)];
}

static inline struct request *
scarlet_latter_request(struct request *rq)
{
	struct rb_node *node = rb_next(&rq->rb_node);

	if (node)
		return rb_entry_rq(node);

	return NULL;
}

static void
scarlet_add_rq_rb(struct scarlet_data *sd, struct request *rq)
{
	struct rb_root *root = scarlet_rb_root(sd, rq);

	elv_rb_add(root, rq);
}

static inline void
scarlet_del_rq_rb(struct scarlet_data *sd, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	if (sd->next_rq[data_dir] == rq)
		sd->next_rq[data_dir] = scarlet_latter_request(rq);

	elv_rb_del(scarlet_rb_root(sd, rq), rq);
}

/*
 * remove rq from rbtree and fifo.
 */
static void scarlet_remove_request(struct request_queue *q, struct request *rq)
{
	struct scarlet_data *sd = q->elevator->elevator_data;

	list_del_init(&rq->queuelist);

	/*
	 * We might not be on the rbtree, if we are doing an insert merge
	 */
	if (!RB_EMPTY_NODE(&rq->rb_node))
		scarlet_del_rq_rb(sd, rq);

	elv_rqhash_del(q, rq);
	if (q->last_merge == rq)
		q->last_merge = NULL;
}

static void scarlet_request_merged(struct request_queue *q, struct request *req,
				   enum elv_merge type)
{
	struct scarlet_data *sd = q->elevator->elevator_data;

	/*
	 * if the merge was a front merge, we need to reposition request
	 */
	if (type == ELEVATOR_FRONT_MERGE) {
		elv_rb_del(scarlet_rb_root(sd, req), req);
		scarlet_add_rq_rb(sd, req);
	}
}

/*
 * Callback function that is invoked after @next has been merged into @req.
 */
static void scarlet_merged_requests(struct request_queue *q, struct request *req,
				    struct request *next)
{
	/*
	 * if next expires before rq, assign its expire time to rq
	 * and move into next position (next will be deleted) in fifo
	 */
	if (!list_empty(&req->queuelist) && !list_empty(&next->queuelist)) {
		if (time_before((unsigned long)next->fifo_time,
				(unsigned long)req->fifo_time)) {
			list_move(&req->queuelist, &next->queuelist);
			req->fifo_time = next->fifo_time;
		}
	}

	/*
	 * kill knowledge of next, this one is a goner
	 */
	scarlet_remove_request(q, next);
}

/*
 * move an entry to dispatch queue
 */
static void
scarlet_move_request(struct scarlet_data *sd, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	sd->next_rq[READ] = NULL;
	sd->next_rq[WRITE] = NULL;
	sd->next_rq[data_dir] = scarlet_latter_request(rq);

	/*
	 * take it off the sort and fifo list
	 */
	scarlet_remove_request(rq->q, rq);
}

/*
 * scarlet_check_fifo returns 0 if there are no expired requests on the fifo,
 * 1 otherwise. Requires !list_empty(&sd->fifo_list[data_dir])
 */
static inline int scarlet_check_fifo(struct scarlet_data *sd, int data_dir)
{
	struct request *rq = rq_entry_fifo(sd->fifo_list[data_dir].next);

	/*
	 * rq is expired!
	 */
	if (time_after_eq(jiffies, (unsigned long)rq->fifo_time))
		return 1;

	return 0;
}

/*
 * For the specified data direction, return the next request to
 * dispatch using arrival ordered lists.
 */
static struct request *
scarlet_fifo_request(struct scarlet_data *sd, int data_dir)
{
	if (list_empty(&sd->fifo_list[data_dir]))
		return NULL;

	return rq_entry_fifo(sd->fifo_list[data_dir].next);
}

/*
 * For the specified data direction, return the next request to
 * dispatch using sector position sorted lists.
 */
static struct request *
scarlet_next_request(struct scarlet_data *sd, int data_dir)
{
	return sd->next_rq[data_dir];
}

/*
 * scarlet_dispatch_requests selects the best request according to
 * read/write expire, fifo_batch, etc
 */
static struct request *__scarlet_dispatch_request(struct scarlet_data *sd)
{
	struct request *rq, *next_rq;
	bool reads, writes;
	int data_dir;

	if (!list_empty(&sd->dispatch)) {
		rq = list_first_entry(&sd->dispatch, struct request, queuelist);
		list_del_init(&rq->queuelist);
		goto done;
	}

	reads = !list_empty(&sd->fifo_list[READ]);
	writes = !list_empty(&sd->fifo_list[WRITE]);

	/*
	 * batches are currently reads XOR writes
	 */
	rq = scarlet_next_request(sd, WRITE);
	if (!rq)
		rq = scarlet_next_request(sd, READ);

	if (rq && sd->batching < sd->fifo_batch)
		/* we have a next request are still entitled to batch */
		goto dispatch_request;

	/*
	 * at this point we are not running a batch. select the appropriate
	 * data direction (read / write)
	 */
	if (reads) {
		BUG_ON(RB_EMPTY_ROOT(&sd->sort_list[READ]));

		if (writes && (sd->starved++ >= sd->writes_starved))
			goto dispatch_writes;

		data_dir = READ;

		goto dispatch_find_request;
	}

	/*
	 * there are either no reads or writes have been starved
	 */
	if (writes) {
dispatch_writes:
		BUG_ON(RB_EMPTY_ROOT(&sd->sort_list[WRITE]));

		sd->starved = 0;

		data_dir = WRITE;

		goto dispatch_find_request;
	}

	return NULL;

dispatch_find_request:
	/*
	 * we are not running a batch, find best request for selected data_dir
	 */
	next_rq = scarlet_next_request(sd, data_dir);
	if (scarlet_check_fifo(sd, data_dir) || !next_rq) {
		/*
		 * A deadline has expired, the last request was in the other
		 * direction, or we have run out of higher-sectored requests.
		 * Start again from the request with the earliest expiry time.
		 */
		rq = scarlet_fifo_request(sd, data_dir);
	} else {
		/*
		 * The last req was the same dir and we have a next request in
		 * sort order. No expired requests so continue on from here.
		 */
		rq = next_rq;
	}

	/*
	 * For a zoned block device, if we only have writes queued and none of
	 * them can be dispatched, rq will be NULL.
	 */
	if (!rq)
		return NULL;

	sd->batching = 0;

dispatch_request:
	/*
	 * rq is the selected appropriate request.
	 */
	sd->batching++;
	scarlet_move_request(sd, rq);
done:
	/*
	 * If the request needs its target zone locked, do it.
	 */
	blk_req_zone_write_lock(rq);
	rq->rq_flags |= RQF_STARTED;
	return rq;
}

/*
 * One confusing aspect here is that we get called for a specific
 * hardware queue, but we may return a request that is for a
 * different hardware queue. This is because mq-deadline has shared
 * state for all hardware queues, in terms of sorting, FIFOs, etc.
 */
static struct request *scarlet_dispatch_request(struct blk_mq_hw_ctx *hctx)
{
	struct scarlet_data *sd = hctx->queue->elevator->elevator_data;
	struct request *rq;

	spin_lock(&sd->lock);
	rq = __scarlet_dispatch_request(sd);
	spin_unlock(&sd->lock);

	return rq;
}

/*
 * Kyber-like async throttling.
 */
static void scarlet_update_depth(struct scarlet_data *sd)
{
	unsigned int pct = READ_ONCE(sd->async_pct);
	unsigned int width = 1U << READ_ONCE(sd->shift);
	unsigned int depth = max(1U, width * pct / 100U);

	WRITE_ONCE(sd->async_depth, depth);
}

static int scarlet_bucket_fn(const struct request *rq)
{
	return req_op(rq) == REQ_OP_READ ? 0 : -1;
}

static void scarlet_stat_timer_fn(struct blk_stat_callback *cb)
{
	struct scarlet_data *sd = cb->data;
	struct blk_rq_stat *stat = &cb->stat[0];
	unsigned int min_pct = clamp(READ_ONCE(sd->async_min_pct),
				     SCARLET_PCT_FLOOR, 100);
	unsigned int max_pct = clamp(READ_ONCE(sd->async_max_pct),
				     (int)min_pct, 100);
	unsigned int pct = READ_ONCE(sd->async_pct);
	u64 target = READ_ONCE(sd->read_lat_nsec);

	if (stat->nr_samples && stat->mean > target)
		pct = max(min_pct, pct / 2);
	else if (!stat->nr_samples || stat->mean < target / 2)
		pct = min(max_pct, pct + SCARLET_PCT_STEP);

	pct = clamp(pct, min_pct, max_pct);
	if (pct != sd->async_pct) {
		WRITE_ONCE(sd->async_pct, pct);
		scarlet_update_depth(sd);
	}
}

static void scarlet_completed_request(struct request *rq, u64 now)
{
	struct scarlet_data *sd = rq->q->elevator->elevator_data;

	/* Only start a stat window when none is running. */
	if (!timer_pending(&sd->cb->timer))
		blk_stat_activate_msecs(sd->cb, SCARLET_WINDOW_MSECS);
}

/*
 * Called by __blk_mq_alloc_request(). The shallow_depth value set here is
 * used by __blk_mq_get_tag().
 */
static void scarlet_limit_depth(unsigned int op, struct blk_mq_alloc_data *data)
{
	struct scarlet_data *sd = data->q->elevator->elevator_data;

	/* Never throttle synchronous I/O. */
	if (op_is_sync(op))
		return;

	data->shallow_depth = READ_ONCE(sd->async_depth);
}

/* Called by blk_mq_update_nr_requests(). */
static void scarlet_depth_updated(struct blk_mq_hw_ctx *hctx)
{
	struct scarlet_data *sd = hctx->queue->elevator->elevator_data;
	struct blk_mq_tags *tags = hctx->sched_tags;
	unsigned int shift = tags->bitmap_tags->sb.shift;
	unsigned int min_depth;

	WRITE_ONCE(sd->shift, shift);
	scarlet_update_depth(sd);

	/* async_depth never drops below this, see SCARLET_PCT_FLOOR. */
	min_depth = max(1U, (1U << shift) * SCARLET_PCT_FLOOR / 100U);
	sbitmap_queue_min_shallow_depth(tags->bitmap_tags, min_depth);
}

static int scarlet_init_hctx(struct blk_mq_hw_ctx *hctx, unsigned int hctx_idx)
{
	scarlet_depth_updated(hctx);
	return 0;
}

static void scarlet_exit_sched(struct elevator_queue *e)
{
	struct scarlet_data *sd = e->elevator_data;

	blk_stat_remove_callback(sd->q, sd->cb);
	blk_stat_free_callback(sd->cb);

	WARN_ON_ONCE(!list_empty(&sd->fifo_list[READ]));
	WARN_ON_ONCE(!list_empty(&sd->fifo_list[WRITE]));

	kfree(sd);
}

/*
 * initialize elevator private data (scarlet_data).
 */
static int scarlet_init_sched(struct request_queue *q, struct elevator_type *e)
{
	struct scarlet_data *sd;
	struct elevator_queue *eq;
	struct blk_stat_callback *cb;

	eq = elevator_alloc(q, e);
	if (!eq)
		return -ENOMEM;

	sd = kzalloc_node(sizeof(*sd), GFP_KERNEL, q->node);
	if (!sd) {
		kobject_put(&eq->kobj);
		return -ENOMEM;
	}

	cb = blk_stat_alloc_callback(scarlet_stat_timer_fn, scarlet_bucket_fn, 1, sd);
	if (!cb) {
		kfree(sd);
		kobject_put(&eq->kobj);
		return -ENOMEM;
	}

	eq->elevator_data = sd;

	sd->q = q;
	sd->cb = cb;
	INIT_LIST_HEAD(&sd->fifo_list[READ]);
	INIT_LIST_HEAD(&sd->fifo_list[WRITE]);
	sd->sort_list[READ] = RB_ROOT;
	sd->sort_list[WRITE] = RB_ROOT;
	sd->fifo_expire[READ] = read_expire;
	sd->fifo_expire[WRITE] = write_expire;
	sd->writes_starved = writes_starved;
	sd->front_merges = 1;
	sd->fifo_batch = fifo_batch;
	sd->read_lat_nsec = read_lat_nsec;
	sd->async_min_pct = async_min_pct;
	sd->async_max_pct = async_max_pct;
	sd->async_pct = async_max_pct;
	sd->shift = 6;
	scarlet_update_depth(sd);
	spin_lock_init(&sd->lock);
	spin_lock_init(&sd->zone_lock);
	INIT_LIST_HEAD(&sd->dispatch);

	blk_stat_add_callback(q, cb);
	blk_stat_enable_accounting(q);

	q->elevator = eq;
	return 0;
}

static int scarlet_request_merge(struct request_queue *q, struct request **rq,
				 struct bio *bio)
{
	struct scarlet_data *sd = q->elevator->elevator_data;
	sector_t sector = bio_end_sector(bio);
	struct request *__rq;

	if (!sd->front_merges)
		return ELEVATOR_NO_MERGE;

	__rq = elv_rb_find(&sd->sort_list[bio_data_dir(bio)], sector);
	if (__rq) {
		BUG_ON(sector != blk_rq_pos(__rq));

		if (elv_bio_merge_ok(__rq, bio)) {
			*rq = __rq;
			if (blk_discard_mergable(__rq))
				return ELEVATOR_DISCARD_MERGE;
			return ELEVATOR_FRONT_MERGE;
		}
	}

	return ELEVATOR_NO_MERGE;
}

static bool scarlet_bio_merge(struct request_queue *q, struct bio *bio,
			      unsigned int nr_segs)
{
	struct scarlet_data *sd = q->elevator->elevator_data;
	struct request *free = NULL;
	bool ret;

	spin_lock(&sd->lock);
	ret = blk_mq_sched_try_merge(q, bio, nr_segs, &free);
	spin_unlock(&sd->lock);

	if (free)
		blk_mq_free_request(free);

	return ret;
}

/*
 * add rq to rbtree and fifo
 */
static void scarlet_insert_request(struct blk_mq_hw_ctx *hctx, struct request *rq,
				   bool at_head)
{
	struct request_queue *q = hctx->queue;
	struct scarlet_data *sd = q->elevator->elevator_data;
	const int data_dir = rq_data_dir(rq);

	/*
	 * This may be a requeue of a write request that has locked its
	 * target zone. If it is the case, this releases the zone lock.
	 */
	blk_req_zone_write_unlock(rq);

	if (blk_mq_sched_try_insert_merge(q, rq))
		return;

	blk_mq_sched_request_inserted(rq);

	if (at_head || blk_rq_is_passthrough(rq)) {
		if (at_head)
			list_add(&rq->queuelist, &sd->dispatch);
		else
			list_add_tail(&rq->queuelist, &sd->dispatch);
	} else {
		scarlet_add_rq_rb(sd, rq);

		if (rq_mergeable(rq)) {
			elv_rqhash_add(q, rq);
			if (!q->last_merge)
				q->last_merge = rq;
		}

		/*
		 * set expire time and add to fifo list
		 */
		rq->fifo_time = jiffies + sd->fifo_expire[data_dir];
		list_add_tail(&rq->queuelist, &sd->fifo_list[data_dir]);
	}
}

static void scarlet_insert_requests(struct blk_mq_hw_ctx *hctx,
				    struct list_head *list, bool at_head)
{
	struct request_queue *q = hctx->queue;
	struct scarlet_data *sd = q->elevator->elevator_data;

	spin_lock(&sd->lock);
	while (!list_empty(list)) {
		struct request *rq;

		rq = list_first_entry(list, struct request, queuelist);
		list_del_init(&rq->queuelist);
		scarlet_insert_request(hctx, rq, at_head);
	}
	spin_unlock(&sd->lock);
}

/*
 * Nothing to do here. This is defined only to ensure that .finish_request
 * method is called upon request completion.
 */
static void scarlet_prepare_request(struct request *rq)
{
}

/*
 * Called from blk_mq_free_request(): release the zone write lock if held.
 */
static void scarlet_finish_request(struct request *rq)
{
	struct request_queue *q = rq->q;

	if (blk_queue_is_zoned(q)) {
		struct scarlet_data *sd = q->elevator->elevator_data;
		unsigned long flags;

		spin_lock_irqsave(&sd->zone_lock, flags);
		blk_req_zone_write_unlock(rq);
		if (!list_empty(&sd->fifo_list[WRITE]))
			blk_mq_sched_mark_restart_hctx(rq->mq_hctx);
		spin_unlock_irqrestore(&sd->zone_lock, flags);
	}
}

static bool scarlet_has_work(struct blk_mq_hw_ctx *hctx)
{
	struct scarlet_data *sd = hctx->queue->elevator->elevator_data;

	return !list_empty_careful(&sd->dispatch) ||
		!list_empty_careful(&sd->fifo_list[0]) ||
		!list_empty_careful(&sd->fifo_list[1]);
}

/*
 * sysfs parts below
 */
static ssize_t scarlet_var_show(int var, char *page)
{
	return sysfs_emit(page, "%d\n", var);
}

static int scarlet_var_store(int *var, const char *page)
{
	int err, val;

	err = kstrtoint(page, 10, &val);
	if (err)
		return err;
	*var = val;
	return 0;
}

#define SHOW_INT(__FUNC, __VAR)						\
static ssize_t __FUNC(struct elevator_queue *e, char *page)		\
{									\
	struct scarlet_data *sd = e->elevator_data;			\
									\
	return scarlet_var_show((__VAR), (page));			\
}
SHOW_INT(scarlet_read_expire_show, jiffies_to_msecs(sd->fifo_expire[READ]));
SHOW_INT(scarlet_write_expire_show, jiffies_to_msecs(sd->fifo_expire[WRITE]));
SHOW_INT(scarlet_writes_starved_show, sd->writes_starved);
SHOW_INT(scarlet_front_merges_show, sd->front_merges);
SHOW_INT(scarlet_fifo_batch_show, sd->fifo_batch);
SHOW_INT(scarlet_async_min_pct_show, sd->async_min_pct);
SHOW_INT(scarlet_async_max_pct_show, sd->async_max_pct);
SHOW_INT(scarlet_async_pct_show, sd->async_pct);
SHOW_INT(scarlet_async_depth_show, sd->async_depth);
#undef SHOW_INT

#define STORE_INT(__FUNC, __PTR, MIN, MAX, __CONV)			\
static ssize_t __FUNC(struct elevator_queue *e, const char *page,	\
		      size_t count)					\
{									\
	struct scarlet_data *sd = e->elevator_data;			\
	int __data, __ret;						\
									\
	__ret = scarlet_var_store(&__data, (page));			\
	if (__ret < 0)							\
		return __ret;						\
	if (__data < (MIN))						\
		__data = (MIN);						\
	else if (__data > (MAX))					\
		__data = (MAX);						\
	*(__PTR) = __CONV(__data);					\
	return count;							\
}
#define STORE_PLAIN(__FUNC, __PTR, MIN, MAX) \
	STORE_INT(__FUNC, __PTR, MIN, MAX, )
#define STORE_MSECS(__FUNC, __PTR, MIN, MAX) \
	STORE_INT(__FUNC, __PTR, MIN, MAX, msecs_to_jiffies)
STORE_MSECS(scarlet_read_expire_store, &sd->fifo_expire[READ], 0, INT_MAX);
STORE_MSECS(scarlet_write_expire_store, &sd->fifo_expire[WRITE], 0, INT_MAX);
STORE_PLAIN(scarlet_writes_starved_store, &sd->writes_starved, INT_MIN, INT_MAX);
STORE_PLAIN(scarlet_front_merges_store, &sd->front_merges, 0, 1);
STORE_PLAIN(scarlet_fifo_batch_store, &sd->fifo_batch, 0, INT_MAX);
STORE_PLAIN(scarlet_async_min_pct_store, &sd->async_min_pct,
	    SCARLET_PCT_FLOOR, 100);
STORE_PLAIN(scarlet_async_max_pct_store, &sd->async_max_pct,
	    SCARLET_PCT_FLOOR, 100);
#undef STORE_PLAIN
#undef STORE_MSECS
#undef STORE_INT

/* read_lat_nsec is u64, handle separately. */
static ssize_t scarlet_read_lat_nsec_show(struct elevator_queue *e, char *page)
{
	struct scarlet_data *sd = e->elevator_data;

	return sysfs_emit(page, "%llu\n", sd->read_lat_nsec);
}

static ssize_t scarlet_read_lat_nsec_store(struct elevator_queue *e,
					   const char *page, size_t count)
{
	struct scarlet_data *sd = e->elevator_data;
	u64 val;
	int ret;

	ret = kstrtou64(page, 10, &val);
	if (ret)
		return ret;
	WRITE_ONCE(sd->read_lat_nsec, max_t(u64, val, 1));
	return count;
}

#define SCARLET_ATTR(name) \
	__ATTR(name, 0644, scarlet_##name##_show, scarlet_##name##_store)
#define SCARLET_ATTR_RO(name) \
	__ATTR(name, 0444, scarlet_##name##_show, NULL)

static struct elv_fs_entry scarlet_attrs[] = {
	SCARLET_ATTR(read_expire),
	SCARLET_ATTR(write_expire),
	SCARLET_ATTR(writes_starved),
	SCARLET_ATTR(front_merges),
	SCARLET_ATTR(fifo_batch),
	SCARLET_ATTR(read_lat_nsec),
	SCARLET_ATTR(async_min_pct),
	SCARLET_ATTR(async_max_pct),
	SCARLET_ATTR_RO(async_pct),
	SCARLET_ATTR_RO(async_depth),
	__ATTR_NULL
};

static struct elevator_type scarlet_iosched = {
	.ops = {
		.depth_updated		= scarlet_depth_updated,
		.limit_depth		= scarlet_limit_depth,
		.insert_requests	= scarlet_insert_requests,
		.dispatch_request	= scarlet_dispatch_request,
		.prepare_request	= scarlet_prepare_request,
		.finish_request		= scarlet_finish_request,
		.completed_request	= scarlet_completed_request,
		.next_request		= elv_rb_latter_request,
		.former_request		= elv_rb_former_request,
		.bio_merge		= scarlet_bio_merge,
		.request_merge		= scarlet_request_merge,
		.requests_merged	= scarlet_merged_requests,
		.request_merged		= scarlet_request_merged,
		.has_work		= scarlet_has_work,
		.init_sched		= scarlet_init_sched,
		.exit_sched		= scarlet_exit_sched,
		.init_hctx		= scarlet_init_hctx,
	},

	.elevator_attrs = scarlet_attrs,
	.elevator_name = "scarlet",
	.elevator_alias = "scarlet-iosched",
	.elevator_features = ELEVATOR_F_ZBD_SEQ_WRITE,
	.elevator_owner = THIS_MODULE,
};
MODULE_ALIAS("scarlet-iosched");

static int __init scarlet_init(void)
{
	return elv_register(&scarlet_iosched);
}

static void __exit scarlet_exit(void)
{
	elv_unregister(&scarlet_iosched);
}

module_init(scarlet_init);
module_exit(scarlet_exit);

MODULE_AUTHOR("VoidPrjct, Jens Axboe, Damien Le Moal, Omar Sandoval");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Scarlet I/O scheduler (mq-deadline + Kyber hybrid)");
