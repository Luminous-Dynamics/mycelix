# Q-MAGE Research Specification: Star-Induced Phonon Representations and Invariant Algebra

**Status:** research specification only; no implementation or scientific result is claimed.  
**Version:** 0.1 · **Date:** 2026-12-16.

## 1. Research objective

The next mathematical bridge after a correct crystal symmetry and q-star result is the **star-induced mode representation**. It carries the action of space-group operations across every arm of a reciprocal-space star, including the small representation at each arm, nonsymmorphic translation phases, and antiunitary time-reversal operations where applicable.

The intended downstream product is a symmetry-checked basis of order-parameter invariants that can be used to construct Landau free-energy expansions and enumerate symmetry-allowed distortions/phase candidates.

This is not a proposal to replace Phonopy or ISODISTORT. Phonopy already computes symmetry-adapted little-group mode subspaces, including time reversal. ISODISTORT already explores structural distortion modes induced by parent-space-group irreducible representations. Q-MAGE's target is an auditable, convention-explicit bridge between these outputs and reproducible materials claims.

## 2. Required input contract

A qualified implementation must take, and hash, all of the following:

1. A fully specified parent structure, lattice setting, origin choice, basis convention, atom order, species, masses, and structure digest.
2. The complete Seitz operation set, with exact integer rotations and exact rational translations; operations must be grouped by the declared setting and tolerance.
3. Exact-rational q-point input and the derived star arms, with the operation-to-arm permutation map and the exact reciprocal-basis convention.
4. A declared small representation at the reference arm, including its basis vectors, dimension, complex/real convention, normalization, gauge, and translation-phase convention. If the representation is obtained from phonon eigenvectors, the force-constant and eigenvector artifacts are mandatory.
5. An explicit antiunitary/time-reversal model. Spinless time reversal, magnetic groups, and spin-space/projective representations are distinct scopes and cannot be silently interchanged.
6. A pinned source implementation and comparator version, with raw output hashes.

A floating-point q-coordinate is not an exact rational q-coordinate. Do not infer a denominator, commensurability, or Umklapp relation from a rounded decimal display.

## 3. Induced-representation construction

Let (G) be the declared space group and (G_q) the subgroup that leaves the reference wavevector (q) invariant modulo a reciprocal-lattice vector under the chosen unitary action. Choose representatives (r_j) for the finite left-coset orbit (G/G_q), one for each star arm (q_j=r_j q).

For any operation (gin G) and arm representative (r_j), determine the unique target arm (j') and little-group element (hin G_q) satisfying

[
g r_j = r_{j'} h.
]

The induced representation is a block-permutation action. In the declared basis, its ((j',j)) block is the small-representation action of (h), with every phase required by the exact Seitz/Bloch convention retained. This compact coset relation defines the indexing; it does **not** authorize dropping nonsymmorphic phases or replacing Seitz operations by rotations alone.

The implementation must document the sign convention used for Bloch phases and convert to/from Phonopy's convention with a tested adapter. Translation characters and fractional screw/glide translations must survive that conversion. If the required factor system is unavailable or inconsistent, the result must abstain rather than silently use a symmorphic approximation.

### Antiunitary operations

Represent a symmetry action as a semilinear operator

[
ho(g)=D(g)K^{a(g)},
]

where (a(g)in{0,1}) and (K) denotes complex conjugation. The multiplication check is therefore

[
D(g_1 g_2)=D(g_1),D(g_2)^{*a(g_1)},
]

with antiunitary parity composed according to the declared magnetic-group extension. Ordinary complex-matrix multiplication without conjugation is not a valid antiunitary check.

The implementation must report unitary and antiunitary operations separately, retain their arm mappings, and test the semilinear group law for all available products. Magnetic spin-space and double-valued representations remain unsupported until explicit extensions and independent references exist.

### Gauge freedom

Degenerate mode bases are not unique. A representation comparison must allow unitary basis changes within the same degenerate subspace and compare gauge-invariant objects or matrices after an explicitly recorded basis alignment. It must not hide an incorrect irrep split/merge by frequency sorting or nearest-frequency matching.

## 4. Invariant-polynomial compiler

Let (eta) collect the complex order-parameter amplitudes over the star arms, with conjugate variables and any real-displacement constraints recorded explicitly.

For a monomial with powers (n_j) of (eta_j) and (m_j) of (eta_j^*), translational invariance requires

[
sum_j (n_j-m_j) q_j in mathbb{Z}^3.
]

This exact momentum-selection rule is necessary but not sufficient: the polynomial must also be invariant under the full induced point/space-group action, including non-symmorphic and antiunitary behavior. The implementation must not infer the selection rule from floating-point q-points.

For a finite, explicitly defined symmetry quotient with a valid linear action on the real order-parameter coordinates, the Reynolds operator provides a construction route:

[
mathcal{R}[p](eta)=rac{1}{|ar G|}sum_{ginar G}p(ho(g)^{-1}eta).
]

For semilinear actions, the polynomial must be expressed on a real coordinate algebra or use a rigorously defined conjugation action. For projective small representations, the required factor-system phases must be incorporated before the invariant calculation. A simple permutation of arm labels is only a toy action and must never be reported as the physical phonon representation.

### Landau use

The compiler should emit, for a bounded polynomial degree:

- a canonical basis of independent invariants;
- exact rational or algebraic coefficients where feasible;
- the degree and momentum content of each invariant;
- the subgroup/order-parameter directions implied by each candidate distortion;
- the source representation, operation set, and phase-convention hashes;
- a completeness status and the exact scope of any proof or bound.

These invariants can then parameterize a free-energy model such as (F(eta,T)=sum_k c_k(T) I_k(eta)). Fitting coefficients is a separate inference task: its numerical/model-form uncertainty must not be conflated with the exact symmetry statement that an invariant is allowed.

## 5. Required mathematical oracles and negative controls

A result cannot qualify without the following checks:

| Test family | Required condition |
|---|---|
| Coset construction | Star arms are covered exactly once; every (g r_j) maps to exactly one (r_{j'}h) |
| Seitz algebra | Closure, identity, inverse, and operation composition pass under the declared setting |
| Reciprocal action | Exact q-star arm mapping agrees with the integer/rational oracle |
| Small representation | Little-group multiplication and unitarity pass within a frozen tolerance |
| Induction | Induced action reproduces the source small representation on the stabilizer and obeys the full group law |
| Nonsymmorphic phases | Screw/glide phase factors agree with independent reference cases, including zone-boundary cases |
| Antiunitary action | Semilinear multiplication, conjugation, and antiunitary arm mappings pass |
| Gauge invariance | Results remain equivalent under basis rotations within a degenerate subspace |
| Invariants | Every output is invariant; completeness is proved or bounded against an independent orbit/Reynolds oracle |
| Unsupported scopes | Magnetic spin-space, partial occupancy, incommensurate superspace, or unknown factor systems abstain explicitly |

Minimum red-team cases: cubic and hexagonal stars; centered conventional and primitive settings; zone-face and zone-edge q-points; commensurate and float-only q-points; screw/glide operations; antiunitary boundary degeneracy; acoustic Γ modes; band crossings with near-equal but symmetry-distinct frequencies; accidental degeneracy; and deliberately permuted atom/eigenvector ordering.

## 6. Independent comparators

- **Phonopy 4.14.x:** crystal symmetry, q little groups, symmetry-adapted phonon modes, and antiunitary handling.
- **Spglib 2.8.0:** operation-set and crystallographic-setting cross-check. It is not a substitute for phonon mode representations.
- **ISODISTORT / ISOTROPY:** parent-space-group irreps, distortion-mode decompositions, and order-parameter directions.
- **Bilbao Crystallographic Server:** direct products and irreducible-representation checks where supported.
- **Independent symbolic oracle:** a small separately implemented exact-group/Reynolds calculation on frozen finite groups.

All comparisons must pin versions, basis conventions, cell settings, origin choices, phase conventions, and raw artifact digests. A command returning no result is `not_run` or `unavailable`, not a pass.

## 7. Proposed implementation sequence

1. **Representation import and convention adapter.** Import validated little-group representation matrices and make phase, basis, mass-weighting, and gauge choices explicit.
2. **Exact coset/star induction.** Build and test the block-permutation structure using exact Seitz operations and rational q-arms.
3. **Semilinear antiunitary support.** Add a separately tested conjugation-aware composition law; do not fold antiunitary operations into an ordinary unitary matrix list.
4. **Factor-system validation.** Add nonsymmorphic screw/glide and zone-boundary cases before claiming a general star-induced representation.
5. **Invariant basis generation.** Add exact momentum selection, Reynolds/orbit construction, Molien-series checks, and independent completeness oracles.
6. **Landau coefficient inference.** Fit coefficients against explicitly scoped static-energy/frozen-mode/finite-temperature evidence, with correlated uncertainty and abstention.
7. **External evaluation.** Compare the same frozen structures and conventions with Phonopy, ISODISTORT, and Bilbao; preserve disagreements.

## 8. Qualification boundary

This specification is research design, not implementation. The current Q-MAGE v0.1 profile contains no full star-induced phonon representation engine and no invariant-polynomial compiler. It produces no claim of completeness, no physical result, and no benchmark score for this work.

The advancement gate is exact group-law and invariant validity on frozen supported cases, followed by external comparator agreement. If a factor system, basis convention, or reference is missing, qualification is blocked.
