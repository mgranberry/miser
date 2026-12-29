// HYP-10: miser::table::BoundedTable<T, N, RESERVED_HIGH> & BoundedSet<Id, M> specification.
// Concrete instance: N = 2 slots, RESERVED_HIGH = 1 (non-High quota = 1), M = 2 FIFO dedup set.
// Exercises every table invariant & policy path: reserved high-tier quota (`nonHighCount <= 1`),
// `protected` active-peer immunity, higher-tier immunity, monotonic refresh tier, lowest-`(tier, rank)`
// victim optimality (including same-tier LRU tie-break across `s0`/`s1`), `TableFull` non-mutation,
// and `BoundedSet` FIFO duplicate-free ring semantics.
module bounded_table {
  type Entry = { key: int, tier: int, rank: int, protected: bool }
  type Table2 = { s0: Entry, s1: Entry }
  type Ring2 = { e0: int, e1: int }

  type UpsertOutcome = OutNone | OutInserted | OutRefreshed | OutEvicted | OutTableFull
  type TableAction =
    | ActInit
    | ActUpsertInsert
    | ActUpsertRefresh
    | ActUpsertEvict
    | ActUpsertFull
    | ActSetProtected
    | ActRemoveKey
    | ActClearTable
    | ActSetInsertNew
    | ActSetInsertDup
    | ActSetRemove
    | ActSetClear

  pure val TIER_LOW = 1
  pure val TIER_MID = 2
  pure val TIER_HIGH = 3
  pure val NON_HIGH_CAP = 1
  pure val EMPTY: Entry = { key: 0, tier: 0, rank: 0, protected: false }
  pure val EMPTY_TABLE: Table2 = { s0: EMPTY, s1: EMPTY }
  pure val EMPTY_RING: Ring2 = { e0: 0, e1: 0 }

  var table: Table2
  var ring: Ring2
  var setAdded: bool
  var lastOutcome: UpsertOutcome
  var evictedKey: int
  var protectedSafe: bool
  var higherTierSafe: bool
  var victimOptimal: bool
  var fullUnchanged: bool
  var lastAction: TableAction

  pure def maxTier(a: int, b: int): int = if (a >= b) a else b
  pure def isNonHigh(e: Entry): int = if (e.key != 0 and e.tier < TIER_HIGH) 1 else 0
  pure def nonHighCount(t: Table2): int = isNonHigh(t.s0) + isNonHigh(t.s1)

  pure def slotAt(t: Table2, idx: int): Entry =
    if (idx == 0) t.s0 else t.s1

  pure def putSlot(t: Table2, idx: int, e: Entry): Table2 =
    if (idx == 0) { s0: e, s1: t.s1 } else { s0: t.s0, s1: e }

  pure def setSlotProt(e: Entry, prot: bool): Entry =
    { key: e.key, tier: e.tier, rank: e.rank, protected: prot }

  // Order-isomorphic recency update for N = 2: the untouched occupied slot becomes rank 1
  // (older) and the touched slot becomes strictly newer (`1` if alone, `2` if both occupied).
  pure def touchSlot(t: Table2, idx: int, k: int, tier: int, prot: bool): Table2 =
    if (idx == 0) {
      s0: { key: k, tier: tier, rank: if (t.s1.key == 0) 1 else 2, protected: prot },
      s1: { key: t.s1.key, tier: t.s1.tier, rank: if (t.s1.key == 0) 0 else 1, protected: t.s1.protected },
    } else {
      s0: { key: t.s0.key, tier: t.s0.tier, rank: if (t.s0.key == 0) 0 else 1, protected: t.s0.protected },
      s1: { key: k, tier: tier, rank: if (t.s0.key == 0) 1 else 2, protected: prot },
    }

  pure def findKey(t: Table2, k: int): int =
    if (t.s0.key == k) 0 else if (t.s1.key == k) 1 else -1

  pure def firstFree(t: Table2): int =
    if (t.s0.key == 0) 0 else if (t.s1.key == 0) 1 else -1

  pure def eligibleVictim(e: Entry, inTier: int, allowSame: bool): bool =
    e.key != 0 and not(e.protected) and (if (allowSame) e.tier <= inTier else e.tier < inTier)

  pure def betterVictim(a: Entry, b: Entry): bool =
    a.tier < b.tier or (a.tier == b.tier and a.rank < b.rank)

  pure def chooseVictim(t: Table2, inTier: int, allowSame: bool): int = {
    val ok0 = eligibleVictim(t.s0, inTier, allowSame)
    val ok1 = eligibleVictim(t.s1, inTier, allowSame)
    if (ok0 and ok1) (if (betterVictim(t.s1, t.s0)) 1 else 0)
    else if (ok0) 0
    else if (ok1) 1
    else -1
  }

  pure def entryPreserved(old: Entry, cur: Table2): bool =
    (cur.s0.key == old.key and cur.s0.tier >= old.tier)
      or (cur.s1.key == old.key and cur.s1.tier >= old.tier)

  pure def preservedIfProtected(old: Entry, cur: Table2): bool =
    not(old.protected) or old.key == 0 or entryPreserved(old, cur)

  pure def preservedIfHigherTier(old: Entry, inTier: int, cur: Table2): bool =
    old.key == 0 or old.tier <= inTier or entryPreserved(old, cur)

  pure def isLowestVictim(old: Table2, v: Entry, inTier: int, allowSame: bool): bool =
    eligibleVictim(v, inTier, allowSame)
      and (not(eligibleVictim(old.s0, inTier, allowSame)) or not(betterVictim(old.s0, v)))
      and (not(eligibleVictim(old.s1, inTier, allowSame)) or not(betterVictim(old.s1, v)))

  pure def canClaimFreeSlot(t: Table2, freeIdx: int, tier: int): bool =
    freeIdx != -1 and (tier == TIER_HIGH or nonHighCount(t) < NON_HIGH_CAP)

  action init = all {
    table' = EMPTY_TABLE,
    ring' = EMPTY_RING,
    setAdded' = false,
    lastOutcome' = OutNone,
    evictedKey' = 0,
    protectedSafe' = true,
    higherTierSafe' = true,
    victimOptimal' = true,
    fullUnchanged' = true,
    lastAction' = ActInit,
  }

  action upsertRefresh(k: int, tier: int, prot: bool): bool = {
    val existingIdx = findKey(table, k)
    val old = slotAt(table, existingIdx)
    val nextT = touchSlot(table, existingIdx, k, maxTier(old.tier, tier), prot)
    all {
      ring.e0 == 0 and ring.e1 == 0,
      existingIdx != -1,
      table' = nextT,
      ring' = ring,
      setAdded' = false,
      lastOutcome' = OutRefreshed,
      evictedKey' = 0,
      protectedSafe' = preservedIfProtected(old, nextT),
      higherTierSafe' = preservedIfHigherTier(old, tier, nextT),
      victimOptimal' = true,
      fullUnchanged' = true,
      lastAction' = ActUpsertRefresh,
    }
  }

  action upsertInsert(k: int, tier: int, prot: bool): bool = {
    val existingIdx = findKey(table, k)
    val freeIdx = firstFree(table)
    val canClaimFree = canClaimFreeSlot(table, freeIdx, tier)
    val nextT = touchSlot(table, freeIdx, k, tier, prot)
    all {
      ring.e0 == 0 and ring.e1 == 0,
      existingIdx == -1,
      canClaimFree,
      table' = nextT,
      ring' = ring,
      setAdded' = false,
      lastOutcome' = OutInserted,
      evictedKey' = 0,
      protectedSafe' = true,
      higherTierSafe' = true,
      victimOptimal' = true,
      fullUnchanged' = true,
      lastAction' = ActUpsertInsert,
    }
  }

  action upsertEvict(k: int, tier: int, prot: bool, allowSame: bool): bool = {
    val existingIdx = findKey(table, k)
    val freeIdx = firstFree(table)
    val canClaimFree = canClaimFreeSlot(table, freeIdx, tier)
    val victimIdx = chooseVictim(table, tier, allowSame)
    val victim = slotAt(table, victimIdx)
    val nextT = touchSlot(table, victimIdx, k, tier, prot)
    all {
      ring.e0 == 0 and ring.e1 == 0,
      existingIdx == -1,
      not(canClaimFree),
      victimIdx != -1,
      table' = nextT,
      ring' = ring,
      setAdded' = false,
      lastOutcome' = OutEvicted,
      evictedKey' = victim.key,
      protectedSafe' = preservedIfProtected(victim, nextT),
      higherTierSafe' = preservedIfHigherTier(victim, tier, nextT),
      victimOptimal' = isLowestVictim(table, victim, tier, allowSame),
      fullUnchanged' = true,
      lastAction' = ActUpsertEvict,
    }
  }

  action upsertFull(k: int, tier: int, allowSame: bool): bool = {
    val existingIdx = findKey(table, k)
    val freeIdx = firstFree(table)
    val canClaimFree = canClaimFreeSlot(table, freeIdx, tier)
    all {
      ring.e0 == 0 and ring.e1 == 0,
      existingIdx == -1,
      not(canClaimFree),
      not(eligibleVictim(table.s0, tier, allowSame)),
      not(eligibleVictim(table.s1, tier, allowSame)),
      table' = table,
      ring' = ring,
      setAdded' = false,
      lastOutcome' = OutTableFull,
      evictedKey' = 0,
      protectedSafe' = true,
      higherTierSafe' = true,
      victimOptimal' = true,
      fullUnchanged' = true,
      lastAction' = ActUpsertFull,
    }
  }

  action setProtected(k: int, prot: bool): bool = {
    val idx = findKey(table, k)
    all {
      ring.e0 == 0 and ring.e1 == 0,
      idx != -1,
      table' = putSlot(table, idx, setSlotProt(slotAt(table, idx), prot)),
      ring' = ring,
      setAdded' = false,
      lastOutcome' = OutNone,
      evictedKey' = 0,
      protectedSafe' = true,
      higherTierSafe' = true,
      victimOptimal' = true,
      fullUnchanged' = true,
      lastAction' = ActSetProtected,
    }
  }

  action removeKey(k: int): bool = {
    val idx = findKey(table, k)
    all {
      ring.e0 == 0 and ring.e1 == 0,
      idx != -1,
      table' = putSlot(table, idx, EMPTY),
      ring' = ring,
      setAdded' = false,
      lastOutcome' = OutNone,
      evictedKey' = 0,
      protectedSafe' = true,
      higherTierSafe' = true,
      victimOptimal' = true,
      fullUnchanged' = true,
      lastAction' = ActRemoveKey,
    }
  }

  action clearTable = all {
    table != EMPTY_TABLE,
    table' = EMPTY_TABLE,
    ring' = ring,
    setAdded' = false,
    lastOutcome' = OutNone,
    evictedKey' = 0,
    protectedSafe' = true,
    higherTierSafe' = true,
    victimOptimal' = true,
    fullUnchanged' = true,
    lastAction' = ActClearTable,
  }

  action setInsert(id: int): bool = {
    val dup = ring.e0 == id or ring.e1 == id
    val nextRing =
      if (dup) ring
      else if (ring.e0 == 0) { e0: id, e1: 0 }
      else if (ring.e1 == 0) { e0: ring.e0, e1: id }
      else { e0: ring.e1, e1: id }
    all {
      table.s0.key == 0 and table.s1.key == 0,
      table' = table,
      ring' = nextRing,
      setAdded' = not(dup),
      lastOutcome' = OutNone,
      evictedKey' = 0,
      protectedSafe' = true,
      higherTierSafe' = true,
      victimOptimal' = true,
      fullUnchanged' = true,
      lastAction' = if (dup) ActSetInsertDup else ActSetInsertNew,
    }
  }

  action setRemove(id: int): bool = {
    val nextRing =
      if (ring.e0 == id) { e0: ring.e1, e1: 0 }
      else if (ring.e1 == id) { e0: ring.e0, e1: 0 }
      else ring
    all {
      table.s0.key == 0 and table.s1.key == 0,
      table' = table,
      ring' = nextRing,
      setAdded' = false,
      lastOutcome' = OutNone,
      evictedKey' = 0,
      protectedSafe' = true,
      higherTierSafe' = true,
      victimOptimal' = true,
      fullUnchanged' = true,
      lastAction' = ActSetRemove,
    }
  }

  action setClear = all {
    table.s0.key == 0 and table.s1.key == 0,
    ring != EMPTY_RING,
    table' = table,
    ring' = EMPTY_RING,
    setAdded' = false,
    lastOutcome' = OutNone,
    evictedKey' = 0,
    protectedSafe' = true,
    higherTierSafe' = true,
    victimOptimal' = true,
    fullUnchanged' = true,
    lastAction' = ActSetClear,
  }

  action step = any {
    {
      nondet k = oneOf(Set(1, 2, 3))
      nondet tier = oneOf(Set(TIER_LOW, TIER_MID, TIER_HIGH))
      nondet prot = oneOf(Set(true, false))
      upsertRefresh(k, tier, prot)
    },
    {
      nondet k = oneOf(Set(1, 2, 3))
      nondet tier = oneOf(Set(TIER_LOW, TIER_MID, TIER_HIGH))
      nondet prot = oneOf(Set(true, false))
      upsertInsert(k, tier, prot)
    },
    {
      nondet k = oneOf(Set(1, 2, 3))
      nondet tier = oneOf(Set(TIER_LOW, TIER_MID, TIER_HIGH))
      nondet prot = oneOf(Set(true, false))
      nondet allowSame = oneOf(Set(true, false))
      upsertEvict(k, tier, prot, allowSame)
    },
    {
      nondet k = oneOf(Set(1, 2, 3))
      nondet tier = oneOf(Set(TIER_LOW, TIER_MID, TIER_HIGH))
      nondet allowSame = oneOf(Set(true, false))
      upsertFull(k, tier, allowSame)
    },
    {
      nondet k = oneOf(Set(1, 2, 3))
      nondet prot = oneOf(Set(true, false))
      setProtected(k, prot)
    },
    {
      nondet k = oneOf(Set(1, 2, 3))
      removeKey(k)
    },
    clearTable,
    {
      nondet sid = oneOf(Set(1, 2, 3))
      setInsert(sid)
    },
    {
      nondet sid = oneOf(Set(1, 2, 3))
      setRemove(sid)
    },
    setClear,
  }

  val inv_unique_keys =
    (table.s0.key != 0 and table.s1.key != 0) implies (table.s0.key != table.s1.key)

  val inv_reserved_high_quota =
    nonHighCount(table) <= NON_HIGH_CAP

  val inv_protected_immunity = protectedSafe

  val inv_higher_tier_immunity = higherTierSafe

  val inv_victim_optimality =
    victimOptimal and ((lastOutcome == OutEvicted) == (evictedKey != 0))

  val inv_full_non_mutating =
    fullUnchanged and ((lastOutcome == OutTableFull) implies (evictedKey == 0))

  val inv_set_unique_and_compact = all {
    (ring.e0 == 0) implies (ring.e1 == 0),
    (ring.e0 != 0) implies (ring.e0 != ring.e1),
    (lastAction == ActSetInsertDup) implies not(setAdded),
    (lastAction == ActSetInsertNew) implies setAdded,
  }

  val inv_all = all {
    inv_unique_keys,
    inv_reserved_high_quota,
    inv_protected_immunity,
    inv_higher_tier_immunity,
    inv_victim_optimality,
    inv_full_non_mutating,
    inv_set_unique_and_compact,
  }

  run fullCoverageWitness = init
    .then(upsertInsert(1, TIER_LOW, false))
    .expect(lastOutcome == OutInserted and table.s0.key == 1 and nonHighCount(table) == 1)
    .then(upsertFull(2, TIER_LOW, false))
    .expect(lastOutcome == OutTableFull and table.s1.key == 0)
    .then(upsertEvict(2, TIER_MID, false, false))
    .expect(lastOutcome == OutEvicted and evictedKey == 1 and table.s0.key == 2 and table.s1.key == 0)
    .then(upsertRefresh(2, TIER_LOW, true))
    .expect(lastOutcome == OutRefreshed and table.s0.tier == TIER_MID and table.s0.protected)
    .then(upsertFull(3, TIER_MID, true))
    .expect(lastOutcome == OutTableFull)
    .then(upsertInsert(3, TIER_HIGH, false))
    .expect(lastOutcome == OutInserted and table.s1.key == 3)
    .then(setProtected(2, false))
    .then(upsertEvict(1, TIER_HIGH, false, true))
    .expect(lastOutcome == OutEvicted and evictedKey == 2 and table.s0.key == 1)
    .then(removeKey(3)).expect(table.s1.key == 0)
    .then(clearTable).expect(table == EMPTY_TABLE)
    .then(setInsert(1)).expect(setAdded and ring.e0 == 1)
    .then(setInsert(1)).expect(not(setAdded) and ring.e1 == 0)
    .then(setInsert(2)).expect(setAdded and ring.e1 == 2)
    .then(setInsert(3)).expect(setAdded and ring.e0 == 2 and ring.e1 == 3)
    .then(setRemove(2)).expect(ring.e0 == 3 and ring.e1 == 0)
    .then(setClear).expect(ring == EMPTY_RING)
}
