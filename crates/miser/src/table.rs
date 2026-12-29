//! Fixed-capacity priority-isolated tables and FIFO dedup sets (`#![no_std]`, zero-heap).
//!
//! ## Which primitive should I use?
//! - **Fixed `[Option<T>; N]` table with tiers, protected active peers, or anti-DoS high-tier
//!   reservation**: implement [`TableEntry`] once on `T` and store `BoundedTable<T, N, RESERVED_HIGH>`.
//! - **Recent-ID / pending-ID dedup without duplicates**: [`BoundedSet<Id, N>`].
//!
//! ```
//! use miser::table::{BoundedTable, TableEntry, UpsertOutcome};
//!
//! #[derive(Clone, Copy, Debug, PartialEq, Eq)]
//! struct Peer { id: u8, tier: u8, rank: u32, active: bool }
//!
//! impl TableEntry for Peer {
//!     type Key = u8;
//!     type Tier = u8;
//!     fn key(&self) -> u8 { self.id }
//!     fn tier(&self) -> u8 { self.tier }
//!     fn eviction_rank(&self) -> u32 { self.rank }
//!     fn is_protected(&self) -> bool { self.active }
//!     fn is_high_tier(&self) -> bool { self.tier == 3 }
//!     fn refresh_from(&mut self, inc: Self) {
//!         if inc.tier > self.tier { self.tier = inc.tier; }
//!         self.rank = inc.rank;
//!         self.active = inc.active;
//!     }
//! }
//!
//! let mut tbl: BoundedTable<Peer, 2, 1> = BoundedTable::new();
//! assert!(matches!(tbl.upsert(Peer { id: 1, tier: 1, rank: 1, active: true }), Ok(UpsertOutcome::Inserted { .. })));
//! // Slot 1 is reserved for high-tier entries (`RESERVED_HIGH = 1`):
//! assert!(tbl.upsert(Peer { id: 2, tier: 1, rank: 2, active: false }).is_err());
//! assert!(matches!(tbl.upsert(Peer { id: 2, tier: 3, rank: 2, active: false }), Ok(UpsertOutcome::Inserted { .. })));
//! ```

/// Policy trait implemented once per stored entry type `T` for [`BoundedTable`].
pub trait TableEntry {
    type Key: Eq;
    type Tier: Ord + Copy;

    fn key(&self) -> Self::Key;
    fn tier(&self) -> Self::Tier;

    /// Lower rank is evicted first within the same replaceable tier (e.g. `u32` touch counter).
    fn eviction_rank(&self) -> u32;

    /// Protected active entries (e.g. `best_anchor`, in-flight reassembler) are immune to eviction.
    fn is_protected(&self) -> bool {
        false
    }

    /// Top-priority entries permitted to occupy the `RESERVED_HIGH` slots.
    fn is_high_tier(&self) -> bool {
        false
    }

    /// Whether `incoming_tier` may evict `self` when the table cannot claim a free slot.
    /// Defaults to strict tier dominance (`!is_protected() && incoming_tier > self.tier()`).
    fn evictable_by(&self, incoming_tier: Self::Tier) -> bool {
        !self.is_protected() && incoming_tier > self.tier()
    }

    /// Merge/refresh an existing entry with the same `key()` (must never downgrade `tier()`).
    fn refresh_from(&mut self, incoming: Self);
}

/// Successful mutation outcome returned by [`BoundedTable::upsert`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UpsertOutcome<T> {
    Inserted { idx: usize },
    Refreshed { idx: usize },
    Evicted { idx: usize, victim: T },
}

/// Returned by [`BoundedTable::upsert`] when no slot can be claimed or evicted.
/// Returns ownership of the rejected entry with `state_after == state_before`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TableFull<T>(pub T);

/// Fixed-capacity `[Option<T>; N]` table enforcing `RESERVED_HIGH` priority quota,
/// protected-entry immunity, optimal lowest-`(tier, eviction_rank)` victim selection,
/// and non-mutating `Err(TableFull)` backpressure.
///
/// # Examples
///
/// Protecting active peers and reserving high-priority capacity under low-tier flood:
/// ```
/// use miser::table::{BoundedTable, TableEntry, TableFull, UpsertOutcome};
///
/// #[derive(Clone, Copy, Debug, PartialEq, Eq)]
/// struct Route { peer: u16, prio: u8, last_seen: u32, is_best_anchor: bool }
///
/// impl TableEntry for Route {
///     type Key = u16;
///     type Tier = u8;
///     fn key(&self) -> u16 { self.peer }
///     fn tier(&self) -> u8 { self.prio }
///     fn eviction_rank(&self) -> u32 { self.last_seen }
///     fn is_protected(&self) -> bool { self.is_best_anchor }
///     fn is_high_tier(&self) -> bool { self.prio >= 2 }
///     fn refresh_from(&mut self, inc: Self) {
///         self.prio = self.prio.max(inc.prio);
///         self.last_seen = inc.last_seen;
///         self.is_best_anchor = inc.is_best_anchor;
///     }
/// }
///
/// // 3 total slots, 1 reserved exclusively for `prio >= 2` (`NON_HIGH_CAP == 2`):
/// let mut routes: BoundedTable<Route, 3, 1> = BoundedTable::new();
/// routes.upsert(Route { peer: 10, prio: 0, last_seen: 1, is_best_anchor: true }).unwrap();
/// routes.upsert(Route { peer: 20, prio: 0, last_seen: 5, is_best_anchor: false }).unwrap();
///
/// // Low-tier flood cannot claim the reserved 3rd slot or evict protected peer 10:
/// assert!(matches!(
///     routes.upsert(Route { peer: 30, prio: 0, last_seen: 9, is_best_anchor: false }),
///     Err(TableFull(_)),
/// ));
///
/// // Mid-tier entry (prio 1) evicts unprotected peer 20 while leaving peer 10 & reserved slot intact:
/// assert!(matches!(
///     routes.upsert(Route { peer: 30, prio: 1, last_seen: 9, is_best_anchor: false }),
///     Ok(UpsertOutcome::Evicted { victim: Route { peer: 20, .. }, .. }),
/// ));
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoundedTable<T, const N: usize, const RESERVED_HIGH: usize = 0> {
    slots: [Option<T>; N],
}

impl<T, const N: usize, const RESERVED_HIGH: usize> Default for BoundedTable<T, N, RESERVED_HIGH> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T, const N: usize, const RESERVED_HIGH: usize> BoundedTable<T, N, RESERVED_HIGH> {
    pub const NON_HIGH_CAP: usize = N.saturating_sub(RESERVED_HIGH);

    pub const fn new() -> Self {
        const {
            assert!(
                RESERVED_HIGH <= N,
                "BoundedTable RESERVED_HIGH cannot exceed capacity N"
            );
        }
        Self {
            slots: [const { None }; N],
        }
    }

    pub const fn as_slots(&self) -> &[Option<T>; N] {
        &self.slots
    }

    /// Retain only occupied entries satisfying `keep`, clearing rejected slots in-place.
    ///
    /// Callers MUST NOT mutate an entry's `key()` or `is_high_tier()` inside `keep` (enforced
    /// via `debug_assert!` in `test`, `debug_assertions`, and `kani` builds).
    pub fn retain(&mut self, mut keep: impl FnMut(&mut T) -> bool)
    where
        T: TableEntry,
    {
        let mut i = 0;
        while i < N {
            let remove = match self.slots[i].as_mut() {
                Some(entry) => {
                    #[cfg(any(test, debug_assertions, kani))]
                    let (old_key, old_high) = (entry.key(), entry.is_high_tier());
                    let kept = keep(entry);
                    #[cfg(any(test, debug_assertions, kani))]
                    if kept {
                        assert!(
                            entry.key() == old_key && entry.is_high_tier() == old_high,
                            "BoundedTable::retain must not mutate entry key() or is_high_tier()"
                        );
                    }
                    !kept
                }
                None => false,
            };
            if remove {
                self.slots[i] = None;
            }
            i += 1;
        }
    }

    pub const fn capacity(&self) -> usize {
        N
    }

    pub fn len(&self) -> usize {
        let mut count = 0;
        let mut i = 0;
        while i < N {
            if self.slots[i].is_some() {
                count += 1;
            }
            i += 1;
        }
        count
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn first_free(&self) -> Option<usize> {
        let mut i = 0;
        while i < N {
            if self.slots[i].is_none() {
                return Some(i);
            }
            i += 1;
        }
        None
    }

    pub fn slot(&self, idx: usize) -> Option<&T> {
        if idx < N {
            self.slots[idx].as_ref()
        } else {
            None
        }
    }

    /// Clear all slots in-place without constructing a temporary `[None; N]` on the stack.
    pub fn clear(&mut self) {
        let mut i = 0;
        while i < N {
            self.slots[i] = None;
            i += 1;
        }
    }
}

impl<T: TableEntry, const N: usize, const RESERVED_HIGH: usize> BoundedTable<T, N, RESERVED_HIGH> {
    pub fn find_idx(&self, key: &T::Key) -> Option<usize> {
        let mut i = 0;
        while i < N {
            if let Some(ref entry) = self.slots[i] {
                if entry.key() == *key {
                    return Some(i);
                }
            }
            i += 1;
        }
        None
    }

    pub fn get(&self, key: &T::Key) -> Option<&T> {
        let idx = self.find_idx(key)?;
        self.slots[idx].as_ref()
    }

    /// Mutate the entry at `idx` in-place while enforcing that its identity (`key()`) and
    /// quota class (`is_high_tier()`) remain unchanged (checked in `test`, `debug_assertions`,
    /// and `kani` builds).
    pub fn update_slot<R>(&mut self, idx: usize, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        if idx >= N {
            return None;
        }
        let entry = self.slots[idx].as_mut()?;
        #[cfg(any(test, debug_assertions, kani))]
        let (old_key, old_high) = (entry.key(), entry.is_high_tier());
        let out = f(entry);
        #[cfg(any(test, debug_assertions, kani))]
        assert!(
            entry.key() == old_key && entry.is_high_tier() == old_high,
            "BoundedTable::update_slot must not mutate entry key() or is_high_tier()"
        );
        Some(out)
    }

    /// Mutate the entry matching `key` in-place while enforcing that its identity (`key()`) and
    /// quota class (`is_high_tier()`) remain unchanged (checked in `test`, `debug_assertions`,
    /// and `kani` builds).
    pub fn update<R>(&mut self, key: &T::Key, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        let idx = self.find_idx(key)?;
        self.update_slot(idx, f)
    }

    pub fn remove(&mut self, key: &T::Key) -> Option<T> {
        let idx = self.find_idx(key)?;
        self.slots[idx].take()
    }

    pub fn non_high_count(&self) -> usize {
        let mut count = 0;
        let mut i = 0;
        while i < N {
            if let Some(ref entry) = self.slots[i] {
                if !entry.is_high_tier() {
                    count += 1;
                }
            }
            i += 1;
        }
        count
    }

    fn select_victim(&self, incoming_tier: T::Tier, incoming_high: bool) -> Option<usize> {
        let mut best: Option<(usize, T::Tier, u32)> = None;
        let mut i = 0;
        while i < N {
            if let Some(ref entry) = self.slots[i] {
                let quota_safe = incoming_high || !entry.is_high_tier();
                if quota_safe && entry.evictable_by(incoming_tier) {
                    let tier = entry.tier();
                    let rank = entry.eviction_rank();
                    let is_better = match best {
                        None => true,
                        Some((_, best_tier, best_rank)) => {
                            tier < best_tier || (tier == best_tier && rank < best_rank)
                        }
                    };
                    if is_better {
                        best = Some((i, tier, rank));
                    }
                }
            }
            i += 1;
        }
        best.map(|(idx, _, _)| idx)
    }

    /// Preflight capacity/tier admission check matching [`Self::upsert`] without mutating
    /// the table.
    ///
    /// Returns `true` iff upserting an entry with `(key, tier, is_high_tier)` would succeed
    /// via refresh, free-slot insertion (respecting `RESERVED_HIGH`), or eviction of an
    /// eligible unprotected victim. Call before arming timers so a rejected admission leaves
    /// no stale timers behind.
    pub fn can_admit(&self, key: &T::Key, tier: T::Tier, is_high_tier: bool) -> bool {
        if self.find_idx(key).is_some() {
            return true;
        }
        let can_claim_free = is_high_tier || self.non_high_count() < Self::NON_HIGH_CAP;
        if can_claim_free && self.first_free().is_some() {
            return true;
        }
        self.select_victim(tier, is_high_tier).is_some()
    }

    /// Insert, refresh, or evict the lowest-`(tier, eviction_rank)` eligible victim.
    ///
    /// Returns `Err(TableFull(incoming))` without mutating any slot if the non-high quota
    /// is saturated and no eligible unprotected victim exists.
    pub fn upsert(&mut self, incoming: T) -> Result<UpsertOutcome<T>, TableFull<T>> {
        if let Some(idx) = self.find_idx(&incoming.key()) {
            if let Some(ref mut existing) = self.slots[idx] {
                existing.refresh_from(incoming);
            }
            return Ok(UpsertOutcome::Refreshed { idx });
        }

        let incoming_high = incoming.is_high_tier();
        let can_claim_free = incoming_high || self.non_high_count() < Self::NON_HIGH_CAP;
        if can_claim_free {
            if let Some(idx) = self.first_free() {
                self.slots[idx] = Some(incoming);
                return Ok(UpsertOutcome::Inserted { idx });
            }
        }

        let Some(victim_idx) = self.select_victim(incoming.tier(), incoming_high) else {
            return Err(TableFull(incoming));
        };
        let Some(victim) = self.slots[victim_idx].replace(incoming) else {
            unreachable!("select_victim only returns occupied slots");
        };
        Ok(UpsertOutcome::Evicted {
            idx: victim_idx,
            victim,
        })
    }
}

/// Fixed-capacity duplicate-free FIFO ring set (`#![no_std]`, zero-heap).
///
/// Stores entries compacted in `0..len` (oldest at index `0`, newest at `len - 1`).
///
/// # Examples
///
/// Recent packet/request ID deduplication with FIFO eviction:
/// ```
/// use miser::table::BoundedSet;
///
/// let mut seen: BoundedSet<u32, 3> = BoundedSet::new();
/// assert!(seen.insert(101));
/// assert!(seen.insert(102));
/// assert!(!seen.insert(101)); // duplicate -> rejected without advancing FIFO
/// assert!(seen.insert(103));
///
/// // Full (`[101, 102, 103]`): inserting `104` evicts oldest `101`:
/// assert!(seen.insert(104));
/// assert!(!seen.contains(&101) && seen.contains(&102) && seen.contains(&104));
///
/// // Removing `103` compacts `[102, 104]` in FIFO order:
/// assert!(seen.remove(&103));
/// assert_eq!((seen.slot(0), seen.slot(1)), (Some(102), Some(104)));
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoundedSet<Id: Copy + Eq, const N: usize> {
    entries: [Option<Id>; N],
    len: u16,
}

impl<Id: Copy + Eq, const N: usize> Default for BoundedSet<Id, N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<Id: Copy + Eq, const N: usize> BoundedSet<Id, N> {
    pub const fn new() -> Self {
        const {
            assert!(
                N <= u16::MAX as usize,
                "BoundedSet capacity exceeds u16::MAX"
            );
        }
        Self {
            entries: [const { None }; N],
            len: 0,
        }
    }

    pub const fn len(&self) -> usize {
        self.len as usize
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn slot(&self, idx: usize) -> Option<Id> {
        if idx < self.len as usize {
            self.entries[idx]
        } else {
            None
        }
    }

    pub fn contains(&self, id: &Id) -> bool {
        let len = self.len as usize;
        let mut i = 0;
        while i < len {
            if self.entries[i].as_ref() == Some(id) {
                return true;
            }
            i += 1;
        }
        false
    }

    /// Insert `id` at the tail. Returns `false` without mutation if `id` is already present
    /// (or `N == 0`); evicts the oldest entry when full.
    pub fn insert(&mut self, id: Id) -> bool {
        if N == 0 || self.contains(&id) {
            return false;
        }
        let len = self.len as usize;
        if len < N {
            self.entries[len] = Some(id);
            self.len += 1;
            return true;
        }
        let mut i = 0;
        while i + 1 < N {
            self.entries[i] = self.entries[i + 1];
            i += 1;
        }
        self.entries[N - 1] = Some(id);
        true
    }

    /// Insert `id` without evicting existing entries.
    ///
    /// - Returns `Ok(false)` without mutation if `id` is already present.
    /// - Returns `Ok(true)` if inserted into a free slot.
    /// - Returns `Err(id)` without mutation if full (or `N == 0`).
    pub fn try_insert_no_evict(&mut self, id: Id) -> Result<bool, Id> {
        if self.contains(&id) {
            return Ok(false);
        }
        let len = self.len as usize;
        if len >= N {
            return Err(id);
        }
        self.entries[len] = Some(id);
        self.len += 1;
        Ok(true)
    }

    /// Remove `id` if present, preserving FIFO order of remaining entries.
    pub fn remove(&mut self, id: &Id) -> bool {
        let len = self.len as usize;
        let mut found = None;
        let mut i = 0;
        while i < len {
            if self.entries[i].as_ref() == Some(id) {
                found = Some(i);
                break;
            }
            i += 1;
        }
        let Some(idx) = found else {
            return false;
        };
        let mut j = idx;
        while j + 1 < len {
            self.entries[j] = self.entries[j + 1];
            j += 1;
        }
        self.len -= 1;
        self.entries[self.len as usize] = None;
        true
    }

    pub fn clear(&mut self) {
        let len = self.len as usize;
        let mut i = 0;
        while i < len {
            self.entries[i] = None;
            i += 1;
        }
        self.len = 0;
    }
}
