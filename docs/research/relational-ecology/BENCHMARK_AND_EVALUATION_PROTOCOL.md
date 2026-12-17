# REE Benchmark and Evaluation Protocol

**Status:** proposed evaluation framework. No efficacy or SOTA superiority claim is made.

## 1. Research baseline

Relevant evidence available by 2026-12-17:

- A preregistered meta-analysis of 280 studies found a pooled short-term RCT effect on loneliness of about SMD -0.50; confidence was low or very low. Long-term analyses covered 1–6 months, not a universal 12-month sustained-effect guarantee. [PubMed record](https://pubmed.ncbi.nlm.nih.gov/41129341/).
- A 2026 scoping review included 115 social-prescribing studies across 16 countries. It identified relational continuity, personalized support, identity development, and meaningful community activity as mechanisms, while noting funding instability, constrained community capacity, workforce pressure, and economic-evaluation gaps. [Review](https://pmc.ncbi.nlm.nih.gov/articles/PMC13437648/).
- The Social Connection Evaluation Measure (SCM), published 24 November 2026, is a 40-item, strengths-based measure with structural, social-support, quality, and affective dimensions. Its initial validation used two Australian national panels (n=545 and n=438). It is a candidate comparator, not a measure already validated for South Africa. [Verhagen et al., 2026](https://doi.org/10.1186/s12963-026-00527-9).
- A preregistered 2026 study of 296 first-year students found that two weeks of daily contact with a human peer reduced loneliness more effectively than the tested supportive chatbot. Population and duration are narrow; this does not establish that every AI use is harmful. [Li et al., 2026](https://doi.org/10.1016/j.jesp.2026.104911).
- Stats SA estimated 3.1 million volunteers aged 15+ in 2024, contributing about 449.5 million hours with an estimated imputed value of R17.5 billion. Volunteering is not the same as household caregiving or all unpaid care. [Stats SA](https://www.statssa.gov.za/?p=19334).

These sources motivate better measurement and implementation evidence; they do not prove REE is novel or effective.

## 2. Benchmark families

Do not collapse the following into one score.

### A. Participant outcomes

Use existing validated measures appropriate to the population and setting. Candidate measures may include UCLA Loneliness, De Jong Gierveld, social support scales, social network indicators, and SCM after local adaptation/permission review.

Before use:
- establish licensing/permission requirements;
- conduct cognitive interviews and translation review;
- evaluate construct validity, reliability, measurement invariance, and responsiveness;
- determine whether a measure is acceptable to participants;
- preserve participant-defined goals alongside standardized instruments.

Do not label a measure South African-validated without appropriate local evidence. Do not invent a “love score.”

### B. Relational trajectories

Record participant-defined, optional outcomes such as:
- welcomed/comfortable;
- recurring participation;
- chose to continue contact;
- relationship became meaningful;
- paused contact;
- ended contact;
- chose solitude;
- found group belonging without close friendship.

A healthy pause or ending is not a negative score. No user must disclose a private relationship history to use an opportunity service.

### C. Opportunity/service reliability

Report separate measures:
- planned occurrences;
- delivered occurrences;
- provider cancellations;
- external cancellations;
- unobserved occurrences;
- newcomer capacity declared;
- capacity last attested and freshness;
- access facts known/unknown/contested/expired.

Core ratios:
- delivery coverage = delivered / planned;
- observation coverage = observed / planned;
- observed delivery rate = delivered / observed.

Always show denominators and missingness. Do not use an observed-only rate to hide unobserved sessions.

### D. Equity and access

Stratify only where ethically appropriate, lawful, adequately powered, and consented. Candidate dimensions include modality, transport burden, cost, language, disability-related access, caregiving/time constraints, age group, and geography. Avoid collecting sensitive characteristics merely because they are interesting.

Report intersectional gaps cautiously; small-cell disclosure and re-identification risk must be controlled.

### E. Care-work sustainability

Report paid hours, preparation, supervision, travel, administration, training, respite, turnover, vacancies, workload, and emotional burden. Essential programme work must be budgeted and paid before expansion. Do not count unpaid labor as free capacity.

### F. Safety/autonomy

Hard gates:
- zero unauthorized disclosure of attendee identity in the target design;
- zero unselected modality recommendations;
- zero unknown access facts represented as attested;
- no coercive attendance, disclosure, reciprocity, or reconciliation;
- documented incident response and independent review;
- right to pause, withdraw, and choose solitude.

A serious safety failure cannot be offset by an efficacy gain.

## 3. Study sequence

### Stage 0 — co-design and feasibility

- Community-defined aims and acceptable modalities.
- Paid co-design and facilitator participation.
- Accessibility and language review.
- Operational audit of actual opportunities.
- Appropriate South African ethics determination and approval before research recruitment/data collection.
- POPIA review and data-flow mapping.
- Safeguarding and referral protocol.

### Stage 1 — feasibility

A small number of recurring opportunities may test recruitment, retention, delivery fidelity, data burden, and safety. This stage does not test superiority.

### Stage 2 — component optimization

Use a preference-compatible MOST design. Only randomize participants among modalities/packages they find acceptable. A separately analyzed preference cohort can be useful but is not automatically causal because of self-selection.

Optimize effectiveness, affordability, scalability, efficiency, and equity subject to hard safety, consent, privacy, and fair-work constraints. Do not maximize engagement or retention irrespective of participant wishes.

### Stage 3 — confirmatory evaluation

Use an active comparator and prespecify:
- one primary outcome and its time point;
- a population-specific meaningful difference;
- estimands and missing-data strategy;
- cluster structure and interference assumptions;
- sample-size/power calculation;
- harms and stopping rules;
- subgroup/equity analyses;
- full economic costing.

If community spillover is a target, select a design that can estimate it, such as randomized saturation or cluster-level assignment. Do not attribute ecosystem effects to individual treatment without a suitable model.

### Stage 4 — independent replication

Independent replication across a different community, language context, or delivery partner is required before broad superiority claims.

## 4. SOTA comparison

REE should be compared against the best relevant service in the target setting, not a weak straw-man:
- existing community support/signposting;
- human befriending/telephone support;
- facilitator-led recurring group activity;
- preference-compatible multimodal support;
- resource-directory-only discovery as a process comparator, not necessarily the sole active control.

The programme should test whether evidence-aware opportunity discovery and continuity support add measurable value over what high-quality human/community services already provide.

## 5. Reporting and open science

Use current SPIRIT/CONSORT requirements appropriate to the design, TIDieR for intervention description, preregistration, versioned protocols, analysis plans, and transparent negative results. Public reporting must not expose participant identities, attendance graphs, or small-cell community data.

## 6. Claims ladder

1. **Specified:** a protocol or contract is authored.
2. **Implemented:** code exists and is reviewed.
3. **Locally tested:** deterministic tests pass.
4. **Integration tested:** multi-agent behavior is exercised.
5. **Operationally observed:** real service delivery is measured.
6. **Feasible:** a community feasibility study meets prespecified gates.
7. **Effective:** a properly powered comparison supports a causal claim.
8. **Replicated:** independent replication supports transportability.

Never skip levels in public claims.
