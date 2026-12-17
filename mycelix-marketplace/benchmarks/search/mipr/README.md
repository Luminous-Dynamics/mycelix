# MIPR search benchmark adapter

This adapter consumes the **published MIPR JSONL/qrels format** and evaluates an ordered retrieval run. It has no runtime dependencies beyond Python 3.10+.

## Dataset

- Dataset: https://huggingface.co/datasets/leequeue/MIPR
- Paper: https://arxiv.org/abs/2611.22509
- License: Apache-2.0 (see the dataset card)
- Queries: 3,522 (Chinese text + situational image)
- Products: 30,731
- Judgments: 447,809 nested query/product labels

The dataset is not vendored into this repository. Download it separately and follow its license and citation requirements.

## Native input format

Queries: JSONL rows with `idx`, `query`, `image_url`.

Corpus: JSONL rows with `item_id`, `title`, `pict_url`, `treecate_full_path`.

Qrels: JSONL rows keyed by `idx`, each with an `items` array containing `item_id` and `final_grade`. Grades are:
- `L1`: optimal solution, gain 2
- `L2`: relevant but partial, gain 1
- `N1`: constraint-violating, gain 0
- `N2`: related but not a solution, gain 0
- `N3`: irrelevant, gain 0

The run format is a JSON array:
```json
[
  {"qid":"1","ranked":[{"did":"product-id","score":0.91}]}
]
```
All query IDs must appear exactly once; each result ID must exist in the corpus; duplicates are rejected. Ranked arrays are already rank-ordered. If scores are supplied, they must be present for all results and descending.

## Run

```bash
python3 evaluate_mipr.py \
  --queries /path/to/mipr_query.jsonl \
  --corpus /path/to/mipr_corpus.jsonl \
  --qrels /path/to/mipr_annotation.jsonl \
  --run /path/to/my_run.json \
  --k 10

python3 -m unittest -v
```

## Metrics

The official MIPR metrics are reported on a 0–100 scale:
- nDCG@k (L1 gain 2, L2 gain 1; other labels zero)
- R-L1@k
- Hit-L1@1
- Hit-L1@k
- SC-R-L1@k (leaf-category recall across L1 solution categories)
- SC-R-L1@k restricted to queries with at least two L1 solution categories

Supplemental diagnostics:
- pooled N1 fraction among all judged returned results (micro-average)
- pooled judged coverage and unjudged-return rate (micro-averages)

Official ranking metrics (nDCG, L1 recall, hit rates, and solution-category recall) are query-macro averages. Supplemental safety/coverage ratios use pooled result counts so short and long result lists are not given equal weight.

Unjudged pairs receive zero gain in nDCG, matching the dataset card, but are separately exposed so a system cannot make its judged coverage appear healthy by returning unassessed products. Unknown corpus IDs and malformed runs fail closed.

## Published reference scores

The MIPR dataset card reports:
- Qwen3-VL-Embedding-8B: nDCG@10 49.23; SC-R-L1@10 61.33; multi-solution SC-R-L1@10 55.86.
- Qwen3-VL-Reranker-8B: nDCG@10 60.11; SC-R-L1@10 71.52; multi-solution SC-R-L1@10 67.00.
- Candidate-pool oracle: nDCG@10 86.04; SC-R-L1@10 82.80; multi-solution SC-R-L1@10 80.22.

These are external reference results, not Mycelix measurements. A valid comparison requires the same query set, candidate pool, image availability, corpus snapshot, ranking cutoff, and grading protocol. MIPR is Chinese Taobao data; it is not a direct estimate of Mycelix performance in other locales or categories.

## Important limitation

This is an evaluator only. It does not train, serve or run a model. It does not provide candidate generation or reranking. Need-resolution and hard-constraint tests must be run separately on Mycelix's own human-judged task corpus.
