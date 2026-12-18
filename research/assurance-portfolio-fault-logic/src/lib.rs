#![forbid(unsafe_code)]
use std::collections::{BTreeMap, BTreeSet};

pub const MAX_NODES: usize = 20_000;
pub const MAX_EDGES: usize = 80_000;
pub const MAX_ARITY: usize = 128;
pub const MAX_ATOMS: usize = 128;
pub const MAX_CUTSETS: usize = 50_000;
pub const MAX_BUDGET: usize = 1_000_000;

#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct FaultDomainKey { pub dimension: u16, pub digest: [u8; 32] }

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Currentness { Current, Stale, Revoked, Unknown }

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Coverage { Complete, Incomplete(String) }

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Gate {
    Atom(FaultDomainKey),
    AllOf(Vec<String>),
    AnyOf(Vec<String>),
    AtLeast { required: usize, children: Vec<String> },
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Node { pub id: String, pub gate: Gate, pub currentness: Currentness, pub coverage: Coverage }

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Model {
    pub id: String,
    pub dimension_schema: [u8; 32],
    pub policy: [u8; 32],
    pub attack_model: [u8; 32],
    pub nodes: Vec<Node>,
    pub roots: Vec<String>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Bindings {
    pub dimension_schema: [u8; 32],
    pub policy: [u8; 32],
    pub attack_model: [u8; 32],
    pub max_candidate_extensions: usize,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Disposition { Complete, Incomplete, BudgetExceeded }

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Report {
    pub disposition: Disposition,
    pub minimal_cut_sets: Vec<BTreeSet<FaultDomainKey>>,
    pub minimum_cut_cardinality: Option<usize>,
    pub candidate_extensions: usize,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    InvalidIdentifier, EmptyRoots, DuplicateRoot, DuplicateNode, DanglingRoot,
    DanglingChild, DuplicateChild, InvalidGate, InvalidThreshold, GateNotCurrent,
    StaleEvidence, RevokedEvidence, InvalidCoverage, NodeLimit, EdgeLimit,
    GateArityLimit, AtomLimit, Cycle, Orphan, SchemaMismatch, PolicyMismatch,
    AttackModelMismatch, ZeroBudget, BudgetTooLarge, BudgetExceeded,
}

fn valid_id(s: &str) -> bool {
    !s.trim().is_empty() && s.len() <= 512 && !s.chars().any(char::is_control)
}

fn child_ids(g: &Gate) -> &[String] {
    match g {
        Gate::Atom(_) => &[],
        Gate::AllOf(xs) | Gate::AnyOf(xs) => xs,
        Gate::AtLeast { children, .. } => children,
    }
}

struct Budget { max: usize, used: usize }
impl Budget {
    fn new(max: usize) -> Result<Self, Error> {
        if max == 0 { return Err(Error::ZeroBudget); }
        if max > MAX_BUDGET { return Err(Error::BudgetTooLarge); }
        Ok(Self { max, used: 0 })
    }
    fn tick(&mut self) -> Result<(), Error> {
        self.used = self.used.checked_add(1).ok_or(Error::BudgetExceeded)?;
        if self.used > self.max { return Err(Error::BudgetExceeded); }
        Ok(())
    }
}

fn validate(m: &Model) -> Result<(BTreeMap<String, &Node>, Vec<String>, bool), Error> {
    if !valid_id(&m.id) { return Err(Error::InvalidIdentifier); }
    if m.roots.is_empty() { return Err(Error::EmptyRoots); }
    if m.roots.len() > 128 || m.roots.iter().any(|x| !valid_id(x)) { return Err(Error::InvalidIdentifier); }
    if m.roots.iter().collect::<BTreeSet<_>>().len() != m.roots.len() { return Err(Error::DuplicateRoot); }
    if m.nodes.len() > MAX_NODES { return Err(Error::NodeLimit); }

    let mut map = BTreeMap::new();
    let mut edges = 0usize;
    let mut atoms = BTreeSet::new();
    let mut incomplete = false;
    for node in &m.nodes {
        if !valid_id(&node.id) { return Err(Error::InvalidIdentifier); }
        if map.insert(node.id.clone(), node).is_some() { return Err(Error::DuplicateNode); }
        if let Coverage::Incomplete(reason) = &node.coverage {
            if reason.trim().is_empty() || reason.len() > 2048 || reason.chars().any(char::is_control) {
                return Err(Error::InvalidCoverage);
            }
            incomplete = true;
        }
        match &node.gate {
            Gate::Atom(key) => match node.currentness {
                Currentness::Current => { atoms.insert(*key); }
                Currentness::Unknown => { incomplete = true; atoms.insert(*key); }
                Currentness::Stale => return Err(Error::StaleEvidence),
                Currentness::Revoked => return Err(Error::RevokedEvidence),
            },
            Gate::AllOf(xs) | Gate::AnyOf(xs) => {
                if node.currentness != Currentness::Current { return Err(Error::GateNotCurrent); }
                if xs.is_empty() { return Err(Error::InvalidGate); }
                if xs.len() > MAX_ARITY { return Err(Error::GateArityLimit); }
                if xs.iter().any(|x| !valid_id(x)) { return Err(Error::InvalidIdentifier); }
                if xs.iter().collect::<BTreeSet<_>>().len() != xs.len() { return Err(Error::DuplicateChild); }
                edges = edges.checked_add(xs.len()).ok_or(Error::EdgeLimit)?;
            }
            Gate::AtLeast { required, children: xs } => {
                if node.currentness != Currentness::Current { return Err(Error::GateNotCurrent); }
                if xs.is_empty() || *required == 0 || *required > xs.len() { return Err(Error::InvalidThreshold); }
                if xs.len() > MAX_ARITY { return Err(Error::GateArityLimit); }
                if xs.iter().any(|x| !valid_id(x)) { return Err(Error::InvalidIdentifier); }
                if xs.iter().collect::<BTreeSet<_>>().len() != xs.len() { return Err(Error::DuplicateChild); }
                edges = edges.checked_add(xs.len()).ok_or(Error::EdgeLimit)?;
            }
        }
        if edges > MAX_EDGES { return Err(Error::EdgeLimit); }
    }
    if atoms.len() > MAX_ATOMS { return Err(Error::AtomLimit); }
    for root in &m.roots { if !map.contains_key(root) { return Err(Error::DanglingRoot); } }
    for node in map.values() {
        for child in child_ids(&node.gate) {
            if !map.contains_key(child) { return Err(Error::DanglingChild); }
        }
    }

    // Iterative three-colour DFS avoids making input graph depth a call-stack bound.
    let mut colour = BTreeMap::<String, u8>::new();
    let mut order = Vec::with_capacity(map.len());
    for start in map.keys() {
        if colour.get(start).copied() == Some(2) { continue; }
        colour.insert(start.clone(), 1);
        let mut stack = vec![(start.clone(), 0usize)];
        while let Some((id, index)) = stack.last().cloned() {
            let xs = child_ids(&map[&id].gate);
            if index < xs.len() {
                let child = xs[index].clone();
                stack.last_mut().expect("non-empty stack").1 += 1;
                match colour.get(&child).copied().unwrap_or(0) {
                    1 => return Err(Error::Cycle),
                    2 => {}
                    _ => { colour.insert(child.clone(), 1); stack.push((child, 0)); }
                }
            } else {
                stack.pop();
                colour.insert(id.clone(), 2);
                order.push(id);
            }
        }
    }
    let mut reachable = BTreeSet::new();
    let mut pending = m.roots.clone();
    while let Some(id) = pending.pop() {
        if !reachable.insert(id.clone()) { continue; }
        pending.extend(child_ids(&map[&id].gate).iter().cloned());
    }
    if reachable.len() != map.len() { return Err(Error::Orphan); }
    Ok((map, order, incomplete))
}

type Cut = BTreeSet<FaultDomainKey>;
type Antichain = Vec<Cut>;

fn normalise(mut xs: Antichain, budget: &mut Budget) -> Result<Antichain, Error> {
    xs.sort_by(|a, b| a.len().cmp(&b.len()).then_with(|| a.cmp(b)));
    xs.dedup();
    let mut out = Vec::new();
    for candidate in xs {
        budget.tick()?;
        if out.iter().any(|old: &Cut| old.is_subset(&candidate)) { continue; }
        out.push(candidate);
        if out.len() > MAX_CUTSETS { return Err(Error::BudgetExceeded); }
    }
    Ok(out)
}

fn union_groups(groups: &[&Antichain], budget: &mut Budget) -> Result<Antichain, Error> {
    let mut candidates = Vec::new();
    for group in groups {
        for cut in *group { budget.tick()?; candidates.push(cut.clone()); }
    }
    normalise(candidates, budget)
}

fn simultaneous_failure(groups: &[&Antichain], budget: &mut Budget) -> Result<Antichain, Error> {
    let mut partial = vec![Cut::new()];
    for group in groups {
        let mut next = Vec::new();
        for left in &partial {
            for right in *group {
                budget.tick()?;
                let mut merged = left.clone();
                merged.extend(right.iter().copied());
                next.push(merged);
            }
        }
        partial = normalise(next, budget)?;
    }
    Ok(partial)
}

// Lazy k-combinations: no complete binomial expansion is allocated up front.
struct Combinations { n: usize, k: usize, indices: Vec<usize>, first: bool, done: bool }
impl Combinations {
    fn new(n: usize, k: usize) -> Self {
        Self { n, k, indices: (0..k.min(n)).collect(), first: true, done: k == 0 || k > n }
    }
}
impl Iterator for Combinations {
    type Item = Vec<usize>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.done { return None; }
        if self.first { self.first = false; return Some(self.indices.clone()); }
        let mut pos = self.k;
        while pos > 0 {
            pos -= 1;
            if self.indices[pos] < self.n - self.k + pos {
                self.indices[pos] += 1;
                for j in pos + 1..self.k { self.indices[j] = self.indices[j - 1] + 1; }
                return Some(self.indices.clone());
            }
        }
        self.done = true;
        None
    }
}

fn compute(m: &Model, nodes: &BTreeMap<String, &Node>, order: &[String], max: usize) -> Result<Report, Error> {
    let mut budget = Budget::new(max)?;
    let mut results = BTreeMap::<String, Antichain>::new();
    for id in order {
        let result = match &nodes[id].gate {
            Gate::Atom(key) => vec![BTreeSet::from([*key])],
            Gate::AllOf(xs) => {
                let groups: Vec<&Antichain> = xs.iter().map(|x| &results[x]).collect();
                union_groups(&groups, &mut budget)?
            }
            Gate::AnyOf(xs) => {
                let groups: Vec<&Antichain> = xs.iter().map(|x| &results[x]).collect();
                simultaneous_failure(&groups, &mut budget)?
            }
            Gate::AtLeast { required, children: xs } => {
                let child_groups: Vec<&Antichain> = xs.iter().map(|x| &results[x]).collect();
                let failed_needed = xs.len() - required + 1;
                let mut candidates = Vec::new();
                for selected in Combinations::new(xs.len(), failed_needed) {
                    budget.tick()?;
                    let groups: Vec<&Antichain> = selected.iter().map(|i| child_groups[*i]).collect();
                    candidates.extend(simultaneous_failure(&groups, &mut budget)?);
                }
                normalise(candidates, &mut budget)?
            }
        };
        results.insert(id.clone(), result);
    }
    let groups: Vec<&Antichain> = m.roots.iter().map(|x| &results[x]).collect();
    let cuts = union_groups(&groups, &mut budget)?;
    let minimum = cuts.iter().map(BTreeSet::len).min();
    Ok(Report { disposition: Disposition::Complete, minimal_cut_sets: cuts,
        minimum_cut_cardinality: minimum, candidate_extensions: budget.used })
}

pub fn analyze(m: &Model, b: Bindings) -> Result<Report, Error> {
    if m.dimension_schema != b.dimension_schema { return Err(Error::SchemaMismatch); }
    if m.policy != b.policy { return Err(Error::PolicyMismatch); }
    if m.attack_model != b.attack_model { return Err(Error::AttackModelMismatch); }
    let (nodes, order, incomplete) = validate(m)?;
    if incomplete {
        return Ok(Report { disposition: Disposition::Incomplete, minimal_cut_sets: vec![],
            minimum_cut_cardinality: None, candidate_extensions: 0 });
    }
    match compute(m, &nodes, &order, b.max_candidate_extensions) {
        Ok(r) => Ok(r),
        Err(Error::BudgetExceeded) => Ok(Report { disposition: Disposition::BudgetExceeded,
            minimal_cut_sets: vec![], minimum_cut_cardinality: None,
            candidate_extensions: b.max_candidate_extensions + 1 }),
        Err(e) => Err(e),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const D: [u8;32] = [1;32];
    const P: [u8;32] = [2;32];
    const A: [u8;32] = [3;32];
    fn key(n:u8, dim:u16) -> FaultDomainKey { FaultDomainKey { dimension:dim, digest:[n;32] } }
    fn atom(id:&str, k:FaultDomainKey) -> Node { Node { id:id.into(), gate:Gate::Atom(k), currentness:Currentness::Current, coverage:Coverage::Complete } }
    fn gate(id:&str, g:Gate) -> Node { Node { id:id.into(), gate:g, currentness:Currentness::Current, coverage:Coverage::Complete } }
    fn model(nodes:Vec<Node>, roots:&[&str]) -> Model { Model { id:"fixture".into(), dimension_schema:D, policy:P, attack_model:A, nodes, roots:roots.iter().map(|x|x.to_string()).collect() } }
    fn bindings(max:usize) -> Bindings { Bindings { dimension_schema:D, policy:P, attack_model:A, max_candidate_extensions:max } }
    fn cuts(m:&Model) -> Vec<Cut> { analyze(m,bindings(100_000)).unwrap().minimal_cut_sets }

    #[test] fn atom_is_singleton_cut() { assert_eq!(cuts(&model(vec![atom("a",key(1,1))],&["a"])),vec![BTreeSet::from([key(1,1)])]); }
    #[test] fn all_of_is_union_of_child_cuts() {
        let m=model(vec![atom("a",key(1,1)),atom("b",key(2,1)),gate("r",Gate::AllOf(vec!["a".into(),"b".into()]))],&["r"]);
        assert_eq!(cuts(&m).into_iter().collect::<BTreeSet<_>>(),BTreeSet::from([BTreeSet::from([key(1,1)]),BTreeSet::from([key(2,1)])]));
    }
    #[test] fn any_of_requires_all_children_to_fail() {
        let m=model(vec![atom("a",key(1,1)),atom("b",key(2,1)),gate("r",Gate::AnyOf(vec!["a".into(),"b".into()]))],&["r"]);
        assert_eq!(cuts(&m),vec![BTreeSet::from([key(1,1),key(2,1)])]);
    }
    #[test] fn two_of_three_threshold_has_pairwise_cuts() {
        let m=model(vec![atom("a",key(1,1)),atom("b",key(2,1)),atom("c",key(3,1)),gate("r",Gate::AtLeast{required:2,children:vec!["a".into(),"b".into(),"c".into()]})],&["r"]);
        assert_eq!(cuts(&m).into_iter().collect::<BTreeSet<_>>(),BTreeSet::from([BTreeSet::from([key(1,1),key(2,1)]),BTreeSet::from([key(1,1),key(3,1)]),BTreeSet::from([key(2,1),key(3,1)])]));
    }
    #[test] fn one_of_three_requires_all_three_failures() {
        let m=model(vec![atom("a",key(1,1)),atom("b",key(2,1)),atom("c",key(3,1)),gate("r",Gate::AtLeast{required:1,children:vec!["a".into(),"b".into(),"c".into()]})],&["r"]);
        assert_eq!(cuts(&m),vec![BTreeSet::from([key(1,1),key(2,1),key(3,1)])]);
    }
    #[test] fn shared_node_aliases_are_one_common_cause() {
        let m=model(vec![atom("x1",key(9,1)),atom("x2",key(9,1)),gate("r",Gate::AnyOf(vec!["x1".into(),"x2".into()]))],&["r"]);
        assert_eq!(cuts(&m),vec![BTreeSet::from([key(9,1)])]);
    }
    #[test] fn same_digest_different_dimensions_stay_distinct() {
        let m=model(vec![atom("a",key(1,1)),atom("b",key(1,2)),gate("r",Gate::AnyOf(vec!["a".into(),"b".into()]))],&["r"]);
        assert_eq!(cuts(&m),vec![BTreeSet::from([key(1,1),key(1,2)])]);
    }
    #[test] fn duplicate_quorum_child_is_rejected() {
        let m=model(vec![atom("a",key(1,1)),gate("r",Gate::AtLeast{required:2,children:vec!["a".into(),"a".into()]})],&["r"]);
        assert_eq!(analyze(&m,bindings(100)),Err(Error::DuplicateChild));
    }
    #[test] fn unknown_currentness_is_incomplete() {
        let n=Node{id:"a".into(),gate:Gate::Atom(key(1,1)),currentness:Currentness::Unknown,coverage:Coverage::Complete};
        let r=analyze(&model(vec![n],&["a"]),bindings(100)).unwrap();
        assert_eq!(r.disposition,Disposition::Incomplete); assert!(r.minimal_cut_sets.is_empty());
    }
    #[test] fn budget_exhaustion_returns_no_partial_result() {
        let mut ns:Vec<Node>=(0..8).map(|i|atom(&format!("a{i}"),key(i+1,1))).collect();
        ns.push(gate("r",Gate::AnyOf((0..8).map(|i|format!("a{i}")).collect())));
        let r=analyze(&model(ns,&["r"]),bindings(5)).unwrap();
        assert_eq!(r.disposition,Disposition::BudgetExceeded); assert!(r.minimal_cut_sets.is_empty()); assert_eq!(r.minimum_cut_cardinality,None);
    }
    #[test] fn lazy_128_choose_64_stops_at_budget() {
        let mut ns:Vec<Node>=(0..128).map(|i|atom(&format!("a{i}"),key(i as u8 + 1,1))).collect();
        ns.push(gate("r",Gate::AtLeast{required:64,children:(0..128).map(|i|format!("a{i}")).collect()}));
        let r=analyze(&model(ns,&["r"]),bindings(32)).unwrap();
        assert_eq!(r.disposition,Disposition::BudgetExceeded); assert!(r.minimal_cut_sets.is_empty());
    }
}
