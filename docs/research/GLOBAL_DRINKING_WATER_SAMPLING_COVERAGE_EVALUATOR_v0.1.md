# Global drinking-water sampling-plan coverage evaluator v0.1

**Status:** Research coverage/evidence reconciler; not a water-safety classifier, compliance certificate, official WHO/JMP estimator or laboratory accreditation verifier.  
**Code:** `research/lise-w3-measurement-admission/src/drinking_water_sampling_coverage.py`  
**Tests:** `research/lise-w3-measurement-admission/tests/test_drinking_water_sampling_coverage.py`

## 1. The key distinction

A laboratory result is not a monitoring programme. A credible safety claim requires a declared system boundary, sampling points, parameter panel, method, schedule, population scope, sampling event, laboratory provenance and quality controls.

This evaluator measures **how much of a predeclared sampling plan is evidenced**. It does not determine whether the measured values are safe. Health-based limits, analyte selection, monitoring frequency, risk triggers, corrective action and reporting duties must be supplied by the applicable WHO-adopted guidance, public-health authority or jurisdictional profile.

A sample for one point, parameter and time cannot be silently promoted to another point, parameter, system, population or period.

## 2. Sampling plan and expected slots

The input binds a sampling-plan profile and optionally a jurisdictional rule profile. The repository bundle validator checks the exact SHA-256 digest of the profile bytes against the sample package's binding. Method-profile and jurisdiction-rule digests still require verification by their upstream canonical resolvers. Each expected slot is the predeclared combination of:
- water system and its boundary;
- sampling point and point role;
- parameter/analyte identifier and name;
- required unit;
- planned time window;
- analytical method profile ID;
- population/scope reference;
- required sample/replicate count;
- any required QC control types.

The expected slot roster must be created before looking at the sample results. Each required replicate is explicit in `required_sample_count`; an extra result cannot manufacture another denominator slot. When more samples are joined to one slot than required, the evaluator deterministically assigns the earliest collection events (collection time, then sample ID) to the planned replicates and reports all other samples as excess. This selection is independent of input row order.

The sampling-point roles distinguish source, raw intake, treatment inlet/outlet, distribution zone, network node, household tap, point of use, shared point, tanker delivery and storage tank. They are not interchangeable.

## 3. Sample evidence contract

Every sample binds:
- unique sample and expected-slot IDs;
- system, point and parameter;
- measured unit;
- collected, received, analyzed and recorded timestamps;
- result state and original result value;
- detection/reporting limits and measurement uncertainty when supplied;
- analytical method ID and digest;
- laboratory identity and declared/verified claim state;
- chain-of-custody status;
- sample quality state;
- evidence digest and optional source artifact reference.

The evaluator checks the method ID against the slot and verifies that the timestamps and collection window are coherent. The method digest is syntax-checked and retained; its bytes must be verified by the upstream method-profile resolver.

The laboratory status is an attributed claim. A declared accreditation status is not authenticated merely because it appears in the input. The evaluator does not validate accreditation bodies, scope, method competence, laboratory proficiency or physical sample identity.

## 4. QC is a separate evidence ledger

QC records bind to a sample and a control type: field blank, trip blank, duplicate, matrix spike, laboratory control, reference material or other.

QC records:
- do not create or fill expected sampling slots;
- do not increase the sample denominator;
- remain linked to the sample they assess;
- preserve PASS, FAIL, INDETERMINATE and NOT_REVIEWED;
- can be required by the sampling slot's predeclared `required_qc_types`.

A required but absent/unreviewed QC item gives `QC_INCOMPLETE`; a required failed control gives `QC_FAILED`. A duplicate QC record of the same type for one sample is not silently counted twice.

## 5. Coverage calculations

Let (N) be the number of predeclared expected sample slots expanded by each slot's required replicate count.

For each slot:
- observed sample count is the number of sample records joined to that slot;
- counted sample count is capped at the slot's required count;
- qualified sample count is the capped count of samples with `sample_quality_state=VALID`, `chain_of_custody_status=COMPLETE` and a non-invalid/non-cancelled result state;
- excess sample records are preserved and reported but do not inflate coverage;
- missing sample count is the unfilled part of the expected count.

The overall observed and qualified coverage are:
[
C_{observed}=rac{sum slots min(observed, required)}{N}
]
[
C_{qualified}=rac{sum slots min(qualified, required)}{N}
]

The evaluator also reports missing slots and coverage by system, point, parameter and planned period. It does not average measured values across different analytes or points.

"Qualified" here refers only to declared record quality and complete chain-of-custody metadata. It does not mean a lab is accredited, a method is fit for a particular legal limit, a sample is representative, or the water is safe.

## 6. Time and historical-as-of rules

- The collection timestamp must be inside the expected slot's planned window.
- Received time must not precede collection time.
- Analysis time must not precede receipt time.
- Recorded time must not precede analysis time.
- Samples recorded after the assessment cutoff are ignored in that historical assessment.
- Samples recorded by the cutoff but not yet analyzed by it are invalid for a completed-result claim.
- QC events after the cutoff are ignored.
- Future evidence cannot rewrite a prior assessment.

A new sample does not erase an older failed result. All records are returned in their slot, and source/history systems retain immutable provenance.

## 7. What the evaluator will not conclude

It will not output `SAFE`, `POTABLE`, `COMPLIANT` or an equivalent status. Its output status is `MEASURED_COVERAGE_ONLY` once the plan/evidence structure is valid. Safety disposition is always `NOT_EVALUATED`.

It does not establish:
- compliance with any chemical, microbiological or radiological limit;
- compliance with WHO guidelines or local law;
- the representativeness of the point or population sample;
- year-round, all-source or system-wide water safety;
- laboratory competence, accreditation or method certification;
- chain-of-custody truth beyond the declared record;
- health impact or risk acceptance;
- corrective-action completion or verified service restoration.

A single favourable sample cannot establish that every household in the system received safe water over a month or year. To make a broader inference, the sampling design needs a separately reviewed representativeness method and appropriate statistical uncertainty analysis.

## 8. Hard-negative benchmark programme

The committed synthetic regression suite contains 42 uniquely named test methods and covers:
- one passing sample at one point does not fill other point/parameter slots;
- missing slots never become passes;
- system, point, parameter, unit, method and time-window mismatch;
- duplicate expected slot and sample IDs;
- future-recorded samples excluded from historical cutoff;
- analysis performed after cutoff rejected for the historical result;
- incomplete/contested chain of custody remains unqualified;
- required QC absent or failed;
- duplicate/orphan QC records;
- QC rows do not increase sample coverage;
- additional samples cannot inflate denominator or coverage beyond 100%, and replicate selection remains deterministic under row reordering;
- non-finite numeric results and invalid result states;
- laboratory self-declaration is reported but not authenticated;
- plan and method profile digest validation.

Proposed gates, not achieved results:
- 100% rejection of frozen plan/point/parameter/unit/time/profile mutation controls;
- zero false safe/compliant claims from missing, invalid or unrepresentative samples;
- exact expected-slot denominator preservation;
- deterministic reproduction of slot/sample/QC coverage;
- all failed, invalid, contested and out-of-plan records retained;
- no annual/system-wide claim without a reviewed representative sampling design.

## 9. Integration

- WHO GDWQ and local health authorities provide health-risk guidance, parameter limits, sampling schedules and corrective-action expectations.
- Jurisdiction profiles bind local numeric requirements and effective dates; this evaluator embeds no global limits.
- Mycelix LISE owns sampling-plan coverage and evidence/claim ceilings.
- Mycelix source/evidence owners remain canonical for provenance and bitemporal records.
- Symtropy owns hydraulic diagnostics and source/network sensor evidence, not the sampling-plan coverage ledger.
- Sol-Atlas can resolve privacy-bounded point/geography references; no duplicate GIS store.
- JMP household survey methods continue to measure service experience and population access; a lab result is not a substitute for those household measures.

## References

- WHO, Guidelines for drinking-water quality, fourth edition with first, second and third addenda (17 June 2026): https://www.who.int/publications/i/item/9789240121225
- WHO, Guidelines for drinking-water quality: small water supplies (15 February 2024): https://www.who.int/publications/i/item/9789240088740
- WHO/UNICEF JMP estimation and household survey methods: https://washdata.org/topics/methods/core-questions
- South African Government Gazette 52814 / GN 6292 (6 June 2025), example of jurisdiction-specific monitoring obligations only: https://www.gov.za/sites/default/files/gcis_document/202506/52814gon6292.pdf

**No safety, compliance or field-effectiveness result is claimed by v0.1.**
