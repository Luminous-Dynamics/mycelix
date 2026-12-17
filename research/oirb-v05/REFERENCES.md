# OIRB v0.5 — Research References

Accessed 2026-12-17. Research preprints and working-group drafts are identified as such.

## Agent permissions and authorization

- Luo et al., *Evaluating Permission Control in LLM Agents: Definitions, Benchmarks, Measurement Validity, and Metrics* (arXiv:2612.08592, 5 Dec 2026): https://arxiv.org/abs/2612.08592  
  Introduces a unified view of granted, authorized, needed and exercised permissions and discusses scope disclosure, behavior-only measurement, observation granularity and repeated-run statistical validity.

- OpenID Foundation, *Agent Auth (AAuth) Working Group* (announced 24 Nov 2026): https://openid.net/announcing-the-agent-auth-aauth-working-group/  
  Covers agent identity, proof of possession, person/organization principals, delegation and authorization across trust domains. OIRB should interoperate with this work rather than create a competing agent-identity protocol.

- NIST, *AI Agent Standards Initiative* (announced 17 Feb 2026): https://www.nist.gov/itl/ai-agent-standards-initiative  
  Standards/interoperability and security context for agentic systems.

- OpenID AuthZEN: https://openid.net/wg/authzen/  
  Authorization API interoperability context.

## Memory and multi-agent interaction

- Yang et al., *MemoryDojo: Benchmarking Poisoning Through LLM Agent Memory* (arXiv:2611.09721, Nov 2026): https://arxiv.org/abs/2611.09721  
  155 multi-session trajectories across four domains and five memory systems; studies propagation of poisoned information through persistent agent memory.

- De Domenico, *Agentic AI needs a science of interaction*, Nature Communications 17, 12038 (published 6 Nov 2026): https://doi.org/10.1038/s41467-026-78879-x  
  Treats interaction architecture/topology as an explanatory and evaluation variable, including the trade-off between information integration and premature consensus.

## Provenance

- W3C, *PROV-O: The PROV Ontology*: https://www.w3.org/TR/prov-o/  
  Vocabulary for describing provenance. PROV-O does not establish the truth of a claim or the independence of measurements.

## Local implementation references

- Existing Mycelix DKG heuristic: https://github.com/Luminous-Dynamics/mycelix/blob/main/mycelix-workspace/sdk/src/dkg/confidence.rs
- Existing DKG type definitions: https://github.com/Luminous-Dynamics/mycelix/blob/main/mycelix-workspace/sdk/src/dkg/mod.rs
- New OIRB origin-independence module (this branch): https://github.com/Luminous-Dynamics/mycelix/blob/research/oirb-v05-evidence-independence-20261217/mycelix-workspace/sdk/src/dkg/independence.rs
- Knowledge app: https://github.com/Luminous-Dynamics/mycelix/tree/main/mycelix-knowledge

The benchmark plan uses these works as interoperability and comparison targets; it does not compare incompatible headline scores.
