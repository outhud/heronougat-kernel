/* Hero M6: the vendor 2.6.35 ONCRPC router uses Android wakelocks; mainline 3.4 has none and this
 * port does not suspend, so they are no-ops. */
#ifndef HERO_WAKELOCK_COMPAT_H
#define HERO_WAKELOCK_COMPAT_H
#define WAKE_LOCK_SUSPEND 0
#define WAKE_LOCK_IDLE 1
struct wake_lock { int unused; };
static inline void wake_lock_init(struct wake_lock *l, int type, const char *name) { }
static inline void wake_lock_destroy(struct wake_lock *l) { }
static inline void wake_lock(struct wake_lock *l) { }
static inline void wake_lock_timeout(struct wake_lock *l, long timeout) { }
static inline void wake_unlock(struct wake_lock *l) { }
static inline int wake_lock_active(struct wake_lock *l) { return 0; }
#endif
