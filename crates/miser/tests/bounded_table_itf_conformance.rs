//! Zero-wildcard Quint ITF conformance replay for `formal/quint/bounded_table.qnt`
//! driving production `miser::table::BoundedTable<TestEntry, 2, 1>` + `BoundedSet<u8, 2>`.

#![forbid(unsafe_code)]

mod common;

use common::itf::{assert_all_actions_covered, ExpectStep, ItfTrace, JsonValue};
use miser::table::{BoundedSet, BoundedTable, TableEntry, TableFull, UpsertOutcome};
use std::cmp::Ordering;
use std::collections::BTreeSet;

const EXPECTED_VARS: &[&str] = &[
    "table",
    "ring",
    "setAdded",
    "lastOutcome",
    "evictedKey",
    "protectedSafe",
    "higherTierSafe",
    "victimOptimal",
    "fullUnchanged",
    "lastAction",
];

const EXPECTED_ACTIONS: &[&str] = &[
    "ActInit",
    "ActUpsertInsert",
    "ActUpsertRefresh",
    "ActUpsertEvict",
    "ActUpsertFull",
    "ActSetProtected",
    "ActRemoveKey",
    "ActClearTable",
    "ActSetInsertNew",
    "ActSetInsertDup",
    "ActSetRemove",
    "ActSetClear",
];

#[derive(Clone, Copy, Debug)]
struct TestTier {
    level: u8,
    allow_same: bool,
}

impl PartialEq for TestTier {
    fn eq(&self, other: &Self) -> bool {
        self.level == other.level
    }
}
impl Eq for TestTier {}

impl PartialOrd for TestTier {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for TestTier {
    fn cmp(&self, other: &Self) -> Ordering {
        self.level.cmp(&other.level)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct TestEntry {
    key: u8,
    tier: TestTier,
    rank: u32,
    protected: bool,
}

impl TableEntry for TestEntry {
    type Key = u8;
    type Tier = TestTier;

    fn key(&self) -> u8 {
        self.key
    }

    fn tier(&self) -> TestTier {
        self.tier
    }

    fn eviction_rank(&self) -> u32 {
        self.rank
    }

    fn is_protected(&self) -> bool {
        self.protected
    }

    fn is_high_tier(&self) -> bool {
        self.tier.level >= 3
    }

    fn evictable_by(&self, incoming: TestTier) -> bool {
        !self.protected
            && if incoming.allow_same {
                self.tier.level <= incoming.level
            } else {
                self.tier.level < incoming.level
            }
    }

    fn refresh_from(&mut self, incoming: Self) {
        if incoming.tier.level > self.tier.level {
            self.tier.level = incoming.tier.level;
        }
        self.rank = incoming.rank;
        self.protected = incoming.protected;
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct SlotView {
    key: u8,
    tier: u8,
    rank: u32,
    protected: bool,
}

fn parse_slot(v: &JsonValue) -> SlotView {
    SlotView {
        key: v.field("key").as_u8(),
        tier: v.field("tier").as_u8(),
        rank: v.field("rank").as_u32(),
        protected: v.field("protected").as_bool(),
    }
}

fn assert_table_matches(
    step: usize,
    action: &str,
    tbl: &BoundedTable<TestEntry, 2, 1>,
    st: &JsonValue,
) {
    let want0 = parse_slot(st.field("table").field("s0"));
    let want1 = parse_slot(st.field("table").field("s1"));

    for (idx, want) in [(0usize, want0), (1usize, want1)] {
        match tbl.slot(idx) {
            None => assert_eq!(
                want.key, 0,
                "step {step} ({action}) slot {idx}: expected occupied"
            ),
            Some(e) => {
                assert_eq!(
                    e.key, want.key,
                    "step {step} ({action}) slot {idx}: key mismatch"
                );
                assert_eq!(
                    e.tier.level, want.tier,
                    "step {step} ({action}) slot {idx}: tier mismatch"
                );
                assert_eq!(
                    e.protected, want.protected,
                    "step {step} ({action}) slot {idx}: protected mismatch"
                );
            }
        }
    }

    // Verify canonicalized Quint ranks (1..=2) are strictly order-isomorphic to Rust `u32` ranks.
    if let (Some(e0), Some(e1)) = (tbl.slot(0), tbl.slot(1)) {
        assert_eq!(
            e0.rank.cmp(&e1.rank),
            want0.rank.cmp(&want1.rank),
            "step {step} ({action}): recency rank order diverged"
        );
    }
}

fn assert_ring_matches(step: usize, action: &str, set: &BoundedSet<u8, 2>, st: &JsonValue) {
    let e0 = st.field("ring").field("e0").as_u8();
    let e1 = st.field("ring").field("e1").as_u8();
    let want0 = if e0 == 0 { None } else { Some(e0) };
    let want1 = if e1 == 0 { None } else { Some(e1) };
    assert_eq!(
        set.slot(0),
        want0,
        "step {step} ({action}) ring e0 mismatch"
    );
    assert_eq!(
        set.slot(1),
        want1,
        "step {step} ({action}) ring e1 mismatch"
    );
}

#[test]
fn bounded_table_itf_conformance_replay() {
    let trace = ItfTrace::load_checked_in("bounded_table.itf.json");
    trace.assert_vars(EXPECTED_VARS);

    let mut tbl: BoundedTable<TestEntry, 2, 1> = BoundedTable::new();
    let mut set: BoundedSet<u8, 2> = BoundedSet::default();
    let mut next_rank: u32 = 0;
    let mut visited = BTreeSet::new();

    for (step, st) in trace.states.iter().enumerate() {
        let action = st.field("lastAction").as_tag();
        visited.insert(action.to_string());
        let expect = ExpectStep::new(&trace.name, step, action);

        let want0 = parse_slot(st.field("table").field("s0"));
        let want1 = parse_slot(st.field("table").field("s1"));
        let want_outcome = st.field("lastOutcome").as_tag();
        let want_evicted = st.field("evictedKey").as_u8();
        let want_added = st.field("setAdded").as_bool();

        match action {
            "ActInit" => assert_eq!(step, 0),
            "ActUpsertInsert" => {
                // Find the newly populated slot compared to current `tbl`.
                let target = if tbl.slot(0).is_none() && want0.key != 0 {
                    want0
                } else {
                    want1
                };
                next_rank += 1;
                let res = tbl.upsert(TestEntry {
                    key: target.key,
                    tier: TestTier {
                        level: target.tier,
                        allow_same: false,
                    },
                    rank: next_rank,
                    protected: target.protected,
                });
                assert!(
                    matches!(res, Ok(UpsertOutcome::Inserted { .. })),
                    "step {step}: expected Inserted"
                );
                assert_eq!(want_outcome, "OutInserted");
            }
            "ActUpsertRefresh" => {
                // The refreshed slot is whichever occupied slot now has the highest Quint rank.
                let target = if want0.rank >= want1.rank {
                    want0
                } else {
                    want1
                };
                next_rank += 1;
                let res = tbl.upsert(TestEntry {
                    key: target.key,
                    tier: TestTier {
                        level: target.tier,
                        allow_same: false,
                    },
                    rank: next_rank,
                    protected: target.protected,
                });
                assert!(
                    matches!(res, Ok(UpsertOutcome::Refreshed { .. })),
                    "step {step}: expected Refreshed"
                );
                assert_eq!(want_outcome, "OutRefreshed");
            }
            "ActUpsertEvict" => {
                // Find the slot whose key was `want_evicted` before the step.
                let victim_idx = tbl.find_idx(&want_evicted).expect("evicted key must exist");
                let victim_tier = tbl.slot(victim_idx).unwrap().tier.level;
                let target = if victim_idx == 0 { want0 } else { want1 };
                let allow_same = target.tier == victim_tier;
                next_rank += 1;
                let res = tbl.upsert(TestEntry {
                    key: target.key,
                    tier: TestTier {
                        level: target.tier,
                        allow_same,
                    },
                    rank: next_rank,
                    protected: target.protected,
                });
                match res {
                    Ok(UpsertOutcome::Evicted { victim, .. }) => {
                        assert_eq!(victim.key, want_evicted, "step {step}: wrong evicted key");
                    }
                    other => panic!("step {step}: expected Evicted, got {other:?}"),
                }
                assert_eq!(want_outcome, "OutEvicted");
            }
            "ActUpsertFull" => {
                // Pick a key not currently in `tbl` with tier 1 (`allow_same = false`) so
                // neither free-slot quota nor victim eviction can succeed.
                let probe_key = (1u8..=3)
                    .find(|k| tbl.find_idx(k).is_none())
                    .expect("3-key domain always has an absent key in N=2 table");
                let before0 = tbl.slot(0).copied();
                let before1 = tbl.slot(1).copied();
                let res = tbl.upsert(TestEntry {
                    key: probe_key,
                    tier: TestTier {
                        level: 1,
                        allow_same: false,
                    },
                    rank: next_rank + 1,
                    protected: false,
                });
                assert!(
                    matches!(res, Err(TableFull(_))),
                    "step {step}: expected TableFull"
                );
                assert_eq!(
                    tbl.slot(0).copied(),
                    before0,
                    "TableFull must not mutate slot 0"
                );
                assert_eq!(
                    tbl.slot(1).copied(),
                    before1,
                    "TableFull must not mutate slot 1"
                );
                assert_eq!(want_outcome, "OutTableFull");
            }
            "ActSetProtected" => {
                // Find whichever slot toggled `protected`.
                let (key, prot) = if tbl.slot(0).is_some_and(|e| e.protected != want0.protected) {
                    (want0.key, want0.protected)
                } else {
                    (want1.key, want1.protected)
                };
                tbl.update(&key, |e| e.protected = prot)
                    .expect("key must exist");
            }
            "ActRemoveKey" => {
                let removed_key = if tbl.slot(0).is_some() && want0.key == 0 {
                    tbl.slot(0).unwrap().key
                } else {
                    tbl.slot(1).unwrap().key
                };
                assert!(
                    tbl.remove(&removed_key).is_some(),
                    "step {step}: expected Some"
                );
            }
            "ActClearTable" => tbl.clear(),
            "ActSetInsertNew" => {
                let e0 = st.field("ring").field("e0").as_u8();
                let e1 = st.field("ring").field("e1").as_u8();
                let newest = if e1 != 0 { e1 } else { e0 };
                let added = set.insert(newest);
                assert_eq!(added, want_added);
                assert!(added);
            }
            "ActSetInsertDup" => {
                let dup_id = set.slot(0).expect("ring must be non-empty on dup");
                let added = set.insert(dup_id);
                assert_eq!(added, want_added);
                assert!(!added);
            }
            "ActSetRemove" => {
                let e0 = st.field("ring").field("e0").as_u8();
                let e1 = st.field("ring").field("e1").as_u8();
                let mut probe = 0u8;
                for i in 0..2 {
                    if let Some(id) = set.slot(i) {
                        if id != e0 && id != e1 {
                            probe = id;
                            break;
                        }
                    }
                }
                if probe != 0 {
                    assert!(set.remove(&probe));
                } else {
                    // Removing absent id is a no-op returning false.
                    assert!(!set.remove(&99));
                }
            }
            "ActSetClear" => set.clear(),
            other => panic!("unhandled Quint action in bounded_table: `{other}`"),
        }

        assert_table_matches(step, action, &tbl, st);
        assert_ring_matches(step, action, &set, st);
        assert!(st.field("protectedSafe").as_bool());
        assert!(st.field("higherTierSafe").as_bool());
        assert!(st.field("victimOptimal").as_bool());
        assert!(st.field("fullUnchanged").as_bool());

        expect.verified();
    }

    assert_all_actions_covered(&trace.name, &visited, EXPECTED_ACTIONS);
}

/// Supplemental deterministic coverage for `BoundedTable` accessors (`retain`, `len`,
/// `is_empty`, `first_free`, `get`, `as_slots`, `non_high_count`) and `BoundedSet` helpers.
#[test]
fn bounded_table_itf_accessors_and_retain() {
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    struct DefaultPolicyEntry {
        key: u8,
        tier: u8,
        rank: u32,
    }
    impl TableEntry for DefaultPolicyEntry {
        type Key = u8;
        type Tier = u8;
        fn key(&self) -> u8 {
            self.key
        }
        fn tier(&self) -> u8 {
            self.tier
        }
        fn eviction_rank(&self) -> u32 {
            self.rank
        }
        fn refresh_from(&mut self, incoming: Self) {
            if incoming.tier > self.tier {
                self.tier = incoming.tier;
            }
            self.rank = incoming.rank;
        }
    }

    let mut plain: BoundedTable<DefaultPolicyEntry, 2, 0> = BoundedTable::default();
    assert_eq!(plain.capacity(), 2);
    plain
        .upsert(DefaultPolicyEntry {
            key: 1,
            tier: 1,
            rank: 1,
        })
        .unwrap();
    plain
        .upsert(DefaultPolicyEntry {
            key: 2,
            tier: 1,
            rank: 2,
        })
        .unwrap();
    assert!(plain
        .upsert(DefaultPolicyEntry {
            key: 3,
            tier: 1,
            rank: 3
        })
        .is_err());
    assert!(matches!(
        plain.upsert(DefaultPolicyEntry { key: 3, tier: 2, rank: 4 }),
        Ok(UpsertOutcome::Evicted { victim, .. }) if victim.key == 1
    ));

    let mut tbl: BoundedTable<TestEntry, 2, 1> = BoundedTable::default();
    assert_eq!(tbl.capacity(), 2);
    assert!(tbl.is_empty());
    assert_eq!(tbl.len(), 0);
    assert_eq!(tbl.first_free(), Some(0));
    assert_eq!(tbl.non_high_count(), 0);
    assert_eq!(tbl.slot(2), None);
    assert_eq!(tbl.update_slot(2, |_| ()), None);
    assert_eq!(tbl.get(&1), None);
    assert_eq!(tbl.remove(&1), None);

    tbl.upsert(TestEntry {
        key: 1,
        tier: TestTier {
            level: 1,
            allow_same: false,
        },
        rank: 1,
        protected: false,
    })
    .unwrap();
    tbl.upsert(TestEntry {
        key: 2,
        tier: TestTier {
            level: 3,
            allow_same: false,
        },
        rank: 2,
        protected: true,
    })
    .unwrap();
    assert_eq!(tbl.len(), 2);
    assert_eq!(tbl.first_free(), None);
    assert_eq!(tbl.non_high_count(), 1);
    assert!(tbl.can_admit(
        &1,
        TestTier {
            level: 0,
            allow_same: false
        },
        false
    ));
    assert!(!tbl.can_admit(
        &9,
        TestTier {
            level: 1,
            allow_same: false
        },
        false
    ));
    assert!(tbl.can_admit(
        &9,
        TestTier {
            level: 2,
            allow_same: false
        },
        false
    ));
    assert_eq!(tbl.get(&2).unwrap().key, 2);
    assert_eq!(tbl.as_slots().len(), 2);
    tbl.update_slot(0, |e| e.rank = 5).unwrap();
    tbl.retain(|e| e.protected);
    assert_eq!(tbl.len(), 1);
    assert!(tbl.can_admit(
        &9,
        TestTier {
            level: 1,
            allow_same: false
        },
        false
    ));
    assert!(tbl.get(&1).is_none());
    assert!(tbl.get(&2).is_some());

    let mut set: BoundedSet<u8, 2> = BoundedSet::default();
    assert!(set.is_empty());
    assert_eq!(set.len(), 0);
    assert_eq!(set.slot(2), None);
    assert!(!set.contains(&1));
    assert!(set.insert(1));
    assert!(set.contains(&1));
    assert!(set.insert(2));
    assert!(set.insert(3));
    assert!(!set.contains(&1));
    assert!(set.contains(&2));
    assert!(set.contains(&3));
    assert_eq!(set.len(), 2);
    assert!(set.remove(&3));
    assert_eq!(set.len(), 1);
    assert!(!set.remove(&9));
}
