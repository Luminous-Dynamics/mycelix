# LFIT-0007 formalization sketch

LFITMissionContextEffects.tla sketches the relationship between mission/policy version, context inventory completeness, taint, independent step-up and resource reservation.

This is a finite-state specification input, not a model-checking result. TLC/Apalache was unavailable in the local environment. Review the model carefully before relying on its invariants: in particular, extend it with multiple concurrent effects, explicit mission update semantics, destination allowlists, taint joins, context expiry and step-up binding tuples. The Python reference model is more detailed in those areas but likewise does not replace a formal or production proof.

Run using TLC when available:
java -cp tla2tools.jar tlc2.TLC -config formal/LFITMissionContextEffects.cfg formal/LFITMissionContextEffects.tla
