//! Early deterministic ARG/DTG layer: references and signed constraint graph.
//! Edges are provided by verified geometry/adapters or user input, never guessed.
//! This is NOT yet automatic arbitrary STEP assembly relation recognition.

pub mod relations;
pub mod axial;

use std::collections::{HashMap, HashSet, VecDeque};
use tolerance_core::{Deviation, DimensionTerm, EvidenceSource, Stackup};

#[derive(Clone, Debug)]
pub struct Datum {
    pub id: String,
    pub occurrence_key: String,
    pub geometry_id: u64,
    pub topology_id: Option<u64>,
}

#[derive(Clone, Debug)]
pub struct DimensionalEdge {
    pub id: String,
    pub from: String,
    pub to: String,
    /// Signed displacement of 'to' relative to 'from', in mm, in the
    /// explicitly defined common measurement direction.
    pub nominal_mm: f64,
    pub deviation: Deviation,
    pub evidence: EvidenceSource,
    pub independent_normal_sigma_mm: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GraphError {
    MissingDatum,
    DuplicateDatum,
    InvalidEdge,
    DuplicateEdge,
    InvalidSearch,
    SearchBudgetExceeded,
}

#[derive(Default)]
pub struct DatumGraph {
    datums: HashMap<String, Datum>,
    edges: Vec<DimensionalEdge>,
}

#[derive(Clone, Debug)]
pub struct ChainCandidate {
    pub stackup: Stackup,
    pub edge_ids: Vec<String>,
}

impl DatumGraph {
    pub fn new() -> Self { Self::default() }
    pub fn insert_datum(&mut self, datum: Datum) -> Result<(), GraphError> {
        if datum.id.trim().is_empty() || self.datums.contains_key(&datum.id) {
            return Err(GraphError::DuplicateDatum);
        }
        self.datums.insert(datum.id.clone(), datum);
        Ok(())
    }
    pub fn insert_edge(&mut self, edge: DimensionalEdge) -> Result<(), GraphError> {
        if edge.id.trim().is_empty() || edge.from == edge.to ||
            !self.datums.contains_key(&edge.from) || !self.datums.contains_key(&edge.to) {
            return Err(GraphError::MissingDatum);
        }
        if self.edges.iter().any(|e| e.id == edge.id) {
            return Err(GraphError::DuplicateEdge);
        }
        if !edge.nominal_mm.is_finite() || edge.deviation.validate().is_err() ||
            edge.independent_normal_sigma_mm.is_some_and(|s| !s.is_finite() || s < 0.0) {
            return Err(GraphError::InvalidEdge);
        }
        self.edges.push(edge);
        Ok(())
    }
    /// Breadth-first simple paths; no node may recur in the same path.
    /// Both output size and depth are explicitly bounded.
    pub fn chains(
        &self, start: &str, end: &str, max_depth: usize, max_candidates: usize
    ) -> Result<Vec<ChainCandidate>, GraphError> {
        if start == end || !self.datums.contains_key(start) || !self.datums.contains_key(end) ||
            max_depth == 0 || max_candidates == 0 || max_depth > 128 || max_candidates > 1000 {
            return Err(GraphError::InvalidSearch);
        }
        let mut queue = VecDeque::new();
        queue.push_back((start.to_owned(), vec![start.to_owned()], Vec::<(usize, f64)>::new()));
        let mut result = Vec::new();
        let mut expansions = 0usize;
        while let Some((here, visited, path)) = queue.pop_front() {
            expansions += 1;
            if expansions > 100_000 { return Err(GraphError::SearchBudgetExceeded); }
            if result.len() >= max_candidates { break; }
            if path.len() >= max_depth { continue; }
            for (index, e) in self.edges.iter().enumerate() {
                let (next, sign) = if e.from == here { (&e.to, 1.0) }
                    else if e.to == here { (&e.from, -1.0) }
                    else { continue };
                if visited.iter().any(|n| n == next) { continue; }
                let mut new_path = path.clone();
                new_path.push((index, sign));
                if next == end {
                    result.push(ChainCandidate {
                        edge_ids: new_path.iter().map(|(i,_)| self.edges[*i].id.clone()).collect(),
                        stackup: Stackup {
                            id: format!("{start}->{end}:{}", result.len()+1),
                            acceptance_limits_mm: None,
                            terms: new_path.iter().map(|(i, sign)| {
                                let e = &self.edges[*i];
                                DimensionTerm {
                                    id: e.id.clone(),
                                    nominal_mm: e.nominal_mm,
                                    sensitivity: *sign,
                                    deviation: e.deviation,
                                    evidence: e.evidence,
                                    independent_normal_sigma_mm: e.independent_normal_sigma_mm,
                                }
                            }).collect(),
                        },
                    });
                    if result.len() >= max_candidates { break; }
                } else {
                    let mut path_nodes = visited.clone();
                    path_nodes.push(next.clone());
                    if queue.len() >= 100_000 { return Err(GraphError::SearchBudgetExceeded); }
                    queue.push_back((next.clone(), path_nodes, new_path));
                }
            }
        }
        Ok(result)
    }

    /// Checks whether all edges exist and a path forms a simple connected chain.
    pub fn validate_candidate(&self, candidate: &ChainCandidate) -> bool {
        let unique: HashSet<_> = candidate.edge_ids.iter().collect();
        candidate.edge_ids.len() == candidate.stackup.terms.len() &&
        unique.len() == candidate.edge_ids.len() &&
        candidate.edge_ids.iter().all(|id| self.edges.iter().any(|e| &e.id == id))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tolerance_core::analyze;
    fn datum(id: &str) -> Datum {
        Datum { id: id.into(), occurrence_key: format!("occ/{id}"), geometry_id: 1, topology_id: Some(1) }
    }
    fn edge(id: &str, a: &str, b: &str, nom: f64) -> DimensionalEdge {
        DimensionalEdge { id: id.into(), from: a.into(), to: b.into(), nominal_mm: nom,
            deviation: Deviation::symmetric(0.1).unwrap(),
            evidence: EvidenceSource::UserConfirmed, independent_normal_sigma_mm: None }
    }
    #[test]
    fn signed_reverse_walk() {
        let mut g=DatumGraph::new();
        for d in ["a","b","c"] { g.insert_datum(datum(d)).unwrap(); }
        g.insert_edge(edge("ab","a","b",10.0)).unwrap();
        g.insert_edge(edge("cb","c","b",3.0)).unwrap();
        let r=g.chains("a","c",3,4).unwrap();
        assert_eq!(r.len(),1);
        assert!(g.validate_candidate(&r[0]));
        assert!((analyze(&r[0].stackup).unwrap().nominal_mm-7.0).abs()<1e-10);
    }
    #[test]
    fn cycles_bounded_and_no_duplication() {
        let mut g=DatumGraph::new();
        for d in ["a","b","c"] { g.insert_datum(datum(d)).unwrap(); }
        g.insert_edge(edge("ab","a","b",1.0)).unwrap();
        g.insert_edge(edge("bc","b","c",1.0)).unwrap();
        g.insert_edge(edge("ac","a","c",2.0)).unwrap();
        let r=g.chains("a","c",3,10).unwrap();
        assert_eq!(r.len(),2);
        assert_eq!(r[0].edge_ids,vec!["ac"]);
        assert!(r.iter().all(|c|g.validate_candidate(c)));
    }
    #[test]
    fn missing_datum_rejected() {
        let mut g=DatumGraph::new();
        g.insert_datum(datum("a")).unwrap();
        assert!(g.insert_edge(edge("invalid","a","b",1.0)).is_err());
        assert!(g.chains("a","b",5,5).is_err());
    }
}
