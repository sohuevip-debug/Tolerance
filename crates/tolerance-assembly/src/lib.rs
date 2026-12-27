//! Early deterministic ARG/DTG layer: references and signed constraint graph.
//! Edges are provided by verified geometry/adapters or user input, never guessed.
//! This is NOT yet automatic arbitrary STEP assembly relation recognition.

pub mod relations;
pub mod axial;
pub mod contact;
pub mod fit;
pub mod mobility;
pub mod semantic;
pub mod catalog;
pub mod approval;
pub mod spatial;
pub mod spatial_allocation;
pub mod mate_sdt;
pub mod datum_candidates;
pub mod gdt;
pub mod datum_321;
pub mod finite_position;
pub mod translation_contact;
pub mod rigid_contact;
pub mod position_sdt;
pub mod training;
pub mod proposal;
pub mod model_draft;
pub mod functional_targets;
pub mod shared_stackup;
pub mod radial_draft;
pub mod spatial_draft;
pub mod joint_fit;
pub mod relation_network;
pub mod auto_model;
pub mod selected_target;
pub mod datum_draft;
pub mod constraint_audit;
pub mod hole_pattern;
pub mod pattern_position;
pub mod rigid_draft;
pub mod rigid_quality;
pub mod rigid_optimization;
pub mod floating_envelope;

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
        let mut adjacency: HashMap<&str, Vec<(usize, &str, f64)>> = HashMap::new();
        for (index, edge) in self.edges.iter().enumerate() {
            adjacency.entry(&edge.from).or_default().push((index, &edge.to, 1.0));
            adjacency.entry(&edge.to).or_default().push((index, &edge.from, -1.0));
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
            let Some(neighbors) = adjacency.get(here.as_str()) else { continue };
            for &(index, next, sign) in neighbors {
                if visited.iter().any(|n| n.as_str() == next) { continue; }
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
                    path_nodes.push(next.to_owned());
                    if queue.len() >= 100_000 { return Err(GraphError::SearchBudgetExceeded); }
                    queue.push_back((next.to_owned(), path_nodes, new_path));
                }
            }
        }
        Ok(result)
    }

    /// Checks whether all edges exist and a path forms a simple connected chain.
    pub fn validate_candidate(&self, candidate: &ChainCandidate) -> bool {
        if candidate.edge_ids.is_empty() || candidate.edge_ids.len() != candidate.stackup.terms.len() { return false; }
        let mut visited = HashSet::new();
        let mut last: Option<&str> = None;
        for (id, term) in candidate.edge_ids.iter().zip(&candidate.stackup.terms) {
            let Some(edge) = self.edges.iter().find(|e| &e.id == id) else { return false; };
            if term.id != edge.id || term.nominal_mm != edge.nominal_mm || term.deviation != edge.deviation ||
                term.evidence != edge.evidence || term.independent_normal_sigma_mm != edge.independent_normal_sigma_mm {
                return false;
            }
            let (from,to) = if term.sensitivity == 1.0 { (edge.from.as_str(), edge.to.as_str()) }
                else if term.sensitivity == -1.0 { (edge.to.as_str(), edge.from.as_str()) } else { return false; };
            if let Some(previous) = last {
                if previous != from { return false; }
            } else { visited.insert(from); }
            if !visited.insert(to) { return false; }
            last = Some(to);
        }
        true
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
    fn candidate_tampering_rejected() {
        let mut g=DatumGraph::new();
        for d in ["a","b","c"] {g.insert_datum(datum(d)).unwrap();}
        g.insert_edge(edge("ab","a","b",1.0)).unwrap();
        g.insert_edge(edge("bc","b","c",2.0)).unwrap();
        let mut c=g.chains("a","c",3,1).unwrap().remove(0);
        c.stackup.terms[0].sensitivity=-1.0;
        assert!(!g.validate_candidate(&c));
        c.stackup.terms[0].sensitivity=1.0;
        c.stackup.terms[1].nominal_mm=200.0;
        assert!(!g.validate_candidate(&c));
    }
    #[test]
    fn missing_datum_rejected() {
        let mut g=DatumGraph::new();
        g.insert_datum(datum("a")).unwrap();
        assert!(g.insert_edge(edge("invalid","a","b",1.0)).is_err());
        assert!(g.chains("a","b",5,5).is_err());
    }
}

 pub mod radial;

pub mod cylinder_field;

pub mod profile_field;

pub mod parametric_profile;

pub mod group_profile;

pub mod parametric_contact;

pub mod parametric_constraints;

pub mod parametric_pose;

pub mod parametric_propagation;

pub mod parametric_sensitivity;

pub mod parametric_quality;

pub mod parametric_semantic;

pub mod parametric_model_draft;

pub mod parametric_model_review;

pub mod parametric_allocation;

pub mod parametric_allocation_advice;

pub mod parametric_risk;

pub mod parametric_route_allocation;

pub mod parametric_continuous_allocation;

pub mod parametric_semantic_feedback;

pub mod parametric_knowledge;

pub mod parametric_datum_targets;

pub mod parametric_contribution;

pub mod parametric_measurement;

pub mod parametric_scenario_edit;

pub mod parametric_chain_graph;

pub mod parametric_allocation_compare;

pub mod parametric_joint_sensitivity;

pub mod parametric_allocation_review;

pub mod parametric_extremes;

pub mod parametric_tradeoffs;

pub mod parametric_process_uncertainty;

pub mod parametric_review_round;

pub mod parametric_workflow;

pub mod parametric_replay;

pub mod datum_frame_transfer;
pub mod parametric_joint_gdt;

pub mod parametric_joint_gdt_policy;

pub mod parametric_joint_pattern;

pub mod parametric_gdt_spec_options;

pub mod parametric_gdt_process_options;

pub mod parametric_gdt_process_plan;

pub mod parametric_gdt_observation_intake;

pub mod floating_case_qualification;

pub mod floating_case_process_options;

pub mod floating_case_sensitivity;

pub mod floating_datum_diagnostics;

pub mod floating_influence;

pub mod floating_case_interactions;

pub mod floating_case_coalitions;

pub mod floating_target_conflicts;

pub mod floating_manufacturing_projection;

pub mod floating_joint_projection;

pub mod floating_joint_allocation;

pub mod floating_joint_allocation_review;

pub mod floating_adaptive_projection;

pub mod floating_box_expansion;

pub mod floating_joint_allocation_rebuild;

pub mod floating_highdimensional;

pub mod floating_observed_cover;

pub mod floating_observed_route_options;
