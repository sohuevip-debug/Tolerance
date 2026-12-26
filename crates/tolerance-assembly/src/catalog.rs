//! No-PMI tolerance suggestions from explicitly supplied engineering tables.
//! A rule is not PMI, and neither geometry uncertainty nor contact equals zero tolerance.
use crate::proposal::Proposal;
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::Deviation;
use tolerance_drafton_bridge::exchange::FaceKey;

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Catalog {
    pub catalog_id:String,
    pub revision:String,
    pub units:String,
    pub rules:Vec<Rule>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rule {
    pub id:String,
    /// Exact source identifier (standard clause, company table or explicit assumption).
    pub source:String,
    pub process:String,
    pub material:String,
    pub grade:String,
    /// Dimensions are positive magnitudes; intervals are (min,max].
    pub min_mm:f64,
    pub max_mm:f64,
    pub lower_mm:f64,
    pub upper_mm:f64,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Context {
    pub document_key:String,
    pub occurrences:Vec<OccurrenceContext>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OccurrenceContext {
    pub occurrence_key:String,
    pub process:String,
    pub material:String,
    pub grade:String,
}
#[derive(Debug,Serialize)]
pub struct SuggestedEdge {
    pub from:FaceKey,
    pub to:FaceKey,
    pub nominal_mm:f64,
    pub status:&'static str,
    pub rule_id:Option<String>,
    pub source:Option<String>,
    /// Signed edge deviations (not magnitude deviations).
    pub lower_deviation_mm:Option<f64>,
    pub upper_deviation_mm:Option<f64>,
    pub requires_engineering_confirmation:bool,
}
#[derive(Debug,Serialize)]
pub struct SuggestionReport {
    pub document_key:String,
    pub catalog_id:String,
    pub catalog_revision:String,
    pub edges:Vec<SuggestedEdge>,
    pub status:&'static str,
}
fn nonempty(s:&str)->bool{!s.trim().is_empty()}
impl Catalog {
    pub fn validate(&self)->Result<(),String>{
        if !nonempty(&self.catalog_id)||!nonempty(&self.revision)||self.units!="mm"||
            self.rules.is_empty()||self.rules.len()>10_000{return Err("invalid catalog metadata".into())}
        let mut ids=BTreeSet::new();
        let mut groups:BTreeMap<_,Vec<&Rule>>=BTreeMap::new();
        for r in &self.rules{
            if ![&r.id,&r.source,&r.process,&r.material,&r.grade].iter().all(|s|nonempty(s))||
                !ids.insert(&r.id)||!r.min_mm.is_finite()||!r.max_mm.is_finite()||
                r.min_mm<0.||r.max_mm<=r.min_mm||
                (Deviation{lower_mm:r.lower_mm,upper_mm:r.upper_mm}).validate().is_err(){
                return Err(format!("invalid tolerance rule {}",r.id))
            }
            groups.entry((&r.process,&r.material,&r.grade)).or_default().push(r);
        }
        for rs in groups.values_mut(){
            rs.sort_by(|a,b|a.min_mm.total_cmp(&b.min_mm));
            if rs.windows(2).any(|w|w[0].max_mm>w[1].min_mm){
                return Err("overlapping catalog ranges for identical context".into())
            }
        }
        Ok(())
    }
}
/// Validate context independently for all consumers, then match dimensions.
pub(crate) fn contexts<'a>(document_key:&str,catalog:&Catalog,context:&'a Context)->Result<BTreeMap<&'a str,&'a OccurrenceContext>,String>{
    catalog.validate()?;
    if context.document_key!=document_key{return Err("catalog context document mismatch".into())}
    let mut by_occ=BTreeMap::new();
    for c in &context.occurrences{
        if ![&c.occurrence_key,&c.process,&c.material,&c.grade].iter().all(|s|nonempty(s))||
            by_occ.insert(c.occurrence_key.as_str(),c).is_some(){return Err("invalid or duplicate process context".into())}
    }
    Ok(by_occ)
}
pub(crate) fn lookup<'a>(catalog:&'a Catalog,c:&OccurrenceContext,d:f64)->Option<&'a Rule>{
    catalog.rules.iter().find(|r|r.process==c.process&&r.material==c.material&&r.grade==c.grade&&d>r.min_mm&&d<=r.max_mm)
}
pub fn suggest(proposal:&Proposal,catalog:&Catalog,context:&Context)->Result<SuggestionReport,String>{
    let by_occ=contexts(&proposal.document_key,catalog,context)?;
    let mut edges=Vec::new();
    for e in &proposal.edges{
        let mut result=SuggestedEdge{from:e.from.clone(),to:e.to.clone(),nominal_mm:e.nominal_mm,
            status:"assembly_link_requires_explicit_deviation",rule_id:None,source:None,
            lower_deviation_mm:None,upper_deviation_mm:None,requires_engineering_confirmation:true};
        if e.kind=="same_occurrence_dimension" && e.from.occurrence_key==e.to.occurrence_key{
            result.status="missing_process_context";
            if let Some(c)=by_occ.get(e.from.occurrence_key.as_str()){
                result.status="no_applicable_rule";
                let d=e.nominal_mm.abs();
                if let Some(r)=lookup(catalog,c,d){
                    let (lower,upper)=if e.nominal_mm<0.{(-r.upper_mm,-r.lower_mm)}else{(r.lower_mm,r.upper_mm)};
                    result.status="catalog_assumption_pending_confirmation";
                    result.rule_id=Some(r.id.clone());result.source=Some(r.source.clone());
                    result.lower_deviation_mm=Some(lower);result.upper_deviation_mm=Some(upper);
                }
            }
        }
        edges.push(result);
    }
    Ok(SuggestionReport{document_key:proposal.document_key.clone(),catalog_id:catalog.catalog_id.clone(),
        catalog_revision:catalog.revision.clone(),edges,status:"suggestions_only_no_pmi_no_distribution_no_yield"})
}
#[cfg(test)]
mod tests{
    use super::*;
    use crate::proposal::ProposedEdge;
    fn fixture()->(Proposal,Catalog,Context){
        let k=|o:&str,id|FaceKey{occurrence_key:o.into(),geometry_id:1,topology_id:id};
        let p=Proposal{document_key:"doc".into(),edges:vec![
            ProposedEdge{from:k("A",1),to:k("A",2),nominal_mm:-10.,kind:"same_occurrence_dimension",requires_user_confirmation:true},
            ProposedEdge{from:k("A",2),to:k("B",1),nominal_mm:0.,kind:"finite_planar_contact_candidate",requires_user_confirmation:true}],
            nominal_mm:-10.,checked_dimension_pairs:1,status:"nominal_only"};
        let r=Rule{id:"demo".into(),source:"synthetic test rule".into(),process:"mill".into(),material:"steel".into(),grade:"demo".into(),min_mm:0.,max_mm:10.,lower_mm:-0.1,upper_mm:0.2};
        let c=Catalog{catalog_id:"demo".into(),revision:"1".into(),units:"mm".into(),rules:vec![r]};
        let x=Context{document_key:"doc".into(),occurrences:vec![OccurrenceContext{occurrence_key:"A".into(),process:"mill".into(),material:"steel".into(),grade:"demo".into()}]};
        (p,c,x)
    }
    #[test]fn signed_rule_and_contact_abstention(){
        let(p,c,x)=fixture();let r=suggest(&p,&c,&x).unwrap();
        assert_eq!(r.edges[0].lower_deviation_mm,Some(-0.2));
        assert_eq!(r.edges[0].upper_deviation_mm,Some(0.1));
        assert!(r.edges[1].lower_deviation_mm.is_none());
        assert!(r.edges.iter().all(|e|e.requires_engineering_confirmation));
    }
    #[test]fn missing_context_and_dimension_range_abstain(){
        let(mut p,c,mut x)=fixture();p.edges[0].nominal_mm=-10.1;
        assert_eq!(suggest(&p,&c,&x).unwrap().edges[0].status,"no_applicable_rule");
        x.occurrences.clear();
        assert_eq!(suggest(&p,&c,&x).unwrap().edges[0].status,"missing_process_context");
        x.document_key="stale".into();assert!(suggest(&p,&c,&x).is_err());
    }
    #[test]fn overlapping_ranges_and_unknown_units_fail(){
        let(_,mut c,_)=fixture();
        let mut r=Rule{id:"second".into(),source:"test".into(),process:"mill".into(),material:"steel".into(),grade:"demo".into(),min_mm:5.,max_mm:20.,lower_mm:-0.1,upper_mm:0.2};
        assert!(c.validate().is_ok());r.min_mm=10.;c.rules.push(r);assert!(c.validate().is_ok());
        c.rules[1].min_mm=9.;assert!(c.validate().is_err());
        c.rules[1].min_mm=10.;c.units="inch".into();assert!(c.validate().is_err());
    }
}
