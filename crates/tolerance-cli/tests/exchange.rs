use tolerance_assembly::{axial,relations};
use tolerance_drafton_bridge::exchange::Exchange;
fn fixture()->(tolerance_drafton_bridge::exchange::ValidatedScene,axial::AxialScenario){
    let raw:Exchange=serde_json::from_str(include_str!("../../../examples/assembly.exchange.json")).unwrap();
    let scene=raw.validate().unwrap();
    let scenario=serde_json::from_str(include_str!("../../../examples/assembly.axial.json")).unwrap();
    (scene,scenario)
}
#[test] fn relation_candidates_do_not_claim_contact() {
    let (scene,_)=fixture();
    let r=relations::discover(&scene,relations::SearchOptions::default()).unwrap();
    assert_eq!(r.checked_pairs,21);
    assert_eq!(r.candidates.iter().filter(|x|x.kind==relations::RelationKind::NearCoplanarPlanes).count(),1);
    assert_eq!(r.candidates.iter().filter(|x|x.kind==relations::RelationKind::CoaxialCylinders).count(),1);
    assert!(r.candidates.iter().all(|x|x.needs_trim_and_semantic_verification));
}
#[test] fn confirmed_chain_gives_reference_envelope() {
    let (scene,s)=fixture();
    let result=axial::evaluate(&scene,&s).unwrap();
    assert_eq!(result.chains.len(),1);
    let r=&result.chains[0].1;
    assert!((r.nominal_mm-30.).abs()<1e-10);
    assert!((r.worst_min_mm-29.7).abs()<1e-10);
    assert!((r.worst_max_mm-30.3).abs()<1e-10);
    assert_eq!(r.worst_case_pass,Some(true));
    assert!(r.predicted_yield.is_none());
}
#[test] fn no_unconfirmed_contact_or_wrong_document() {
    let (scene,mut s)=fixture();
    s.edges[1].confirmed_assembly_link=false;
    assert!(axial::evaluate(&scene,&s).is_err());
    s.edges[1].confirmed_assembly_link=true;s.document_key="wrong".into();
    assert!(axial::evaluate(&scene,&s).is_err());
}
#[test] fn bounded_search_explicitly_reports_truncation() {
    let (scene,_)=fixture();let opts=relations::SearchOptions{max_pairs:2,..Default::default()};
    let r=relations::discover(&scene,opts).unwrap();
    assert!(r.truncated);assert_eq!(r.checked_pairs,2);
}
#[test] fn reverse_chain_changes_sign_and_interval() {
    let (scene,mut s)=fixture();
    std::mem::swap(&mut s.start,&mut s.end);
    s.acceptance_limits_mm=None;
    let r=axial::evaluate(&scene,&s).unwrap();
    assert!((r.chains[0].1.nominal_mm+30.).abs()<1e-10);
    assert!((r.chains[0].1.worst_min_mm+30.3).abs()<1e-10);
}
