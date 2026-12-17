# South African local-intent seed corpus v0.1

**Status:** 48 synthetic English (South Africa) seeds; unjudged; not a benchmark result.  
**Purpose:** define task coverage for a consented, human-judged Mycelix search benchmark.

## Contents

- `queries-en-ZA-v0.1.jsonl`: 48 synthetic buyer/provider need descriptions.
- `qrels-template.csv`: adjudication schema for query-candidate judgments.
- `validate_seed_corpus.py`: structural checks only.

## Task coverage

The seeds cover exact product, substitution, complement, repair, rental, service, capability, group purchasing, comparison, shared access and multi-path need resolution. Constraints include dimensions, repairability, compatibility, quantity, geography, currency/complete cost, condition, safety evidence and delivery.

The seeds intentionally include South African context such as Rand-denominated budgets and locality/fulfilment areas, but they do **not** claim to represent the distribution of South African search traffic.

## Important limitations

- These are synthetic test prompts, not user logs and not human relevance judgments.
- No products, offers, sellers, prices, availability, credentials or material claims are attached.
- Expected relations are annotation hypotheses, not ground truth.
- There are no Afrikaans, isiZulu, isiXhosa, Sesotho, Setswana or code-switched translations yet. Do not auto-translate and label them as native queries. Engage native speakers, preserve their wording and obtain consent.
- Do not report nDCG, recall, task success or model quality from this seed file alone.

## Annotation protocol

1. Freeze a candidate catalogue snapshot and exact version/hash.
2. Two independent assessors judge each query-candidate pair for usefulness grade, relation type and every hard constraint.
3. Grades: 3 = directly resolves the need; 2 = useful, explicit alternative/partial resolution; 1 = weak/adjacent; 0 = unrelated, contradictory or unsafe. Relation is a separate label.
4. Hard-constraint results are pass/fail/unknown/not-applicable. Unknown is not a pass.
5. Record the source and scope of each material fact. An unjudged result remains unjudged; it is not assigned grade 0.
6. Adjudicate disagreements; report Cohen's kappa/ordinal agreement or Krippendorff's alpha as appropriate, plus raw agreement and disagreement reasons.
7. Split by task family before tuning; keep paraphrases and near-duplicates in one split.
8. Keep exact geographic address and participant identity out of public benchmark records. Use city/region-level scope only when volunteered and sufficient.

## Proposed size

Use these 48 prompts as seed coverage only. Build a minimum 300–500-query human-judged development/holdout set before making comparative performance claims. Add additional queries from participants, service providers and accessibility/local-language communities with informed consent.

## Reproduction

```bash
python3 validate_seed_corpus.py queries-en-ZA-v0.1.jsonl
```
