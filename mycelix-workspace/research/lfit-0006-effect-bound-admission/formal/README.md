# LFIT-0006 formal model sketches

These small TLA+ specifications isolate one critical property.

- `LFITSharedJournal.tla` models an authoritative journal with one shared `consumed` set and one shared budget. Repeated consumption of an effect is disabled and the total budget is conserved.
- `LFITClonedSnapshots.tla` models two independently restored local snapshots initialized from the same complete grant and replay state. Each replica can locally consume the same effect once. The global invariants should fail after both replicas consume it.

The cloned model is intentionally an expected counterexample, not a design to deploy. The safety claim only holds when all spendable admissions are serialized by one non-forked authority domain or when offline authority has an independently demonstrated non-forkable holder and disjoint pre-allocation.

## Running with TLC

With `tla2tools.jar` available:

```bash
java -cp tla2tools.jar tlc2.TLC -config formal/LFITSharedJournal.cfg formal/LFITSharedJournal.tla
java -cp tla2tools.jar tlc2.TLC -config formal/LFITClonedSnapshots.cfg formal/LFITClonedSnapshots.tla
```

The first configuration is expected to satisfy all declared invariants. The second is expected to return an invariant violation and a two-step counterexample in which replica A and replica B each reserve 80 from copied snapshots of a 100-unit grant for the same effect ID.

These specs have not been executed with TLC or Apalache in the current environment. Their presence is a formalization input, not a model-checking result. The Python reference model and tests are separate executable checks.
