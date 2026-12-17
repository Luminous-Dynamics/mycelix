# IPB-S16 research note: selective verifiability, information acquisition and dynamic mechanisms

**Date:** 18 December 2026  
**Status:** literature-informed benchmark hypothesis; not a field result.

## 1. From maximum transparency to selective verifiability

Accountability does not require every investigative action to be visible to every participant at every moment. A verifier may need to protect an audit seed, search path, sampling frame, whistleblower identity or inquiry sequence until a declared inspection window closes. At the same time, authorization, evidence custody, source lineage, findings, reasons, conflicts, access history and post-window audit records remain inspectable by parties and independent reviewers entitled to see them.

This is not blanket secrecy. It is a purpose-bound, role-scoped and time-bounded policy with independent review, audit logs, anti-retaliation safeguards and an appeal path. Lawful withholding must not be treated as misconduct.

Griffin and Lee's 2026 empirical accounting/finance study uses the SEC EDGAR traffic-log disclosure period as a natural experiment. The authors report that institutional investors reduced filing-download activity when information-acquisition actions became observable, with associated deterioration in several market-quality measures for firms with higher institutional trading. This is one capital-markets setting; it does not prove all public-sector audit or institutional investigation is chilled by visibility. It motivates testing rather than assuming maximum process transparency is always beneficial.

Reference: Griffin & Lee, “Observable Versus Unobservable Information Acquisition: The Differential Effect on Information Acquisition and Market Quality,” first published 11 August 2026. https://doi.org/10.1111/acfi.70275

## 2. Jointly design incentives and information production

Guoqiang Tian's dynamic mechanism-design paper, revised 1 December 2026, studies contracting, information-production technology and disclosure jointly under hidden actions. Information acquisition, learning, disclosure and private choices interact through dynamic incentives; the paper develops joint perfect Bayesian equilibrium and recursive incentive-compatibility results. This is theory with auction and financial-contracting applications, not an operational audit protocol.

Reference: Tian, “A Theory of Dynamic Mechanism Design with Endogenous Information and Hidden Actions,” revised 1 December 2026. https://people.tamu.edu/~gtian/A%20Theory%20of%20Dynamic%20Mechanism%20Design%20with%20Endogenous%20Information%20and%20Hidden%20Actions_2026-12-01.pdf

**S16 implication:** evidence is not an exogenous input. Model who chooses to acquire it, what it costs, what is learned, who can see the acquisition, what is disclosed, how other actors adapt, and what can be reconstructed afterward.

## 3. Dynamic constrained games under uncertainty

Chang et al. (UAI 2026) formulate robust constrained Markov games with adversarial transition uncertainty and cost constraints. They define a robust-feasible Nash equilibrium concept and propose a tractable relaxation because exact computation is intractable in general. The grid-world experiments demonstrate a bounded framework, not a general solution to institutional governance.

Reference: Chang et al., “Robust Constrained Markov Games: Multi-Agent Decision-Making under Model Uncertainty and Constraints,” UAI 2026, PMLR 337:1003–1033. https://proceedings.mlr.press/v337/chang26a.html

**S16 implication:** use matched robust-game comparators only where transition, information, constraint and equilibrium semantics align. Reuse #6813/#6820; do not create a second solver or compare unlike game forms.

## 4. Proposed observability experiment

On the same authorized evidence pool and institutional world, compare:
1. Public-before-window audit/search choices.
2. Restricted investigative process during the window.
3. Post-window verifiability of commitment, authority, custody, lineage, reasons and disposition.
4. Minimal versus detailed authorized evidence disclosure, using #6687 while holding source rights and recipient authority fixed.

Measure acquisition rate/quality, missed-harm and false-safe rates, audit evasion, leakage, chilling/retaliation, false-adverse and wrongful-hold rates, reviewer reconstruction accuracy, time to challenge/remedy, participant burden and legitimate information acquisition separately.

## 5. Owner boundaries

- #6687 owns disclosure-granularity experimental design and analysis.
- #6089 owns rights-aware distributed information acquisition and provenance.
- #6252 owns decision-conditioned evidence acquisition/VoI.
- #6887 owns minimum independent evidence recovery.
- #6140 owns observation proposition/source/coverage/temporal/independence semantics.
- #6031 owns challenge custody; #4835 owns evaluator/oracle separation.
- #6069/#3126 own bitemporal replay and contested/open-world uncertainty.

IPB-S16 owns only the composition scenario and matched benchmark protocol. It must not implement a second acquisition planner, privacy engine, disclosure optimizer, evidence store or game solver.

## 6. Claim ceiling

The literature motivates a testable hypothesis, not a universal rule that investigations should be hidden. Public fixtures are synthetic known-answer controls. Confirmatory evaluation requires preregistration, independent adjudication, lawful authority and purpose review, privacy assessment and evaluator independence.
