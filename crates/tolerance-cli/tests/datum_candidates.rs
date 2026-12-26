use tolerance_assembly::{contact,fit,datum_candidates};
use tolerance_drafton_bridge::exchange::Exchange;
fn fixture()->(tolerance_drafton_bridge::exchange::ValidatedScene,contact::TrimInput,fit::CylinderTrimInput){
    (serde_json::from_str::<Exchange>(include_str!("../../../examples/assembly.exchange.json")).unwrap().validate().unwrap(),
    serde_json::from_str(include_str!("../../../examples/assembly.trim.json")).unwrap(),
    serde_json::from_str(include_str!("../../../examples/assembly.cylinders.json")).unwrap())
}
#[test]fn finite_contact_and_fit_generate_datum_hypotheses_and_span(){
    let(s,p,c)=fixture();let r=datum_candidates::discover(&s,&p,&c).unwrap();
    assert_eq!(r.datum_candidates.len(),4);assert_eq!(r.axial_targets.len(),1);
    assert_eq!(r.axial_targets[0].nominal_mm,30.);
    assert!(r.datum_candidates.iter().all(|d|d.requires_engineering_confirmation));
    assert!(r.axial_targets[0].requires_engineering_confirmation);
}
#[test]fn missing_trim_does_not_infer_from_support_surfaces(){
    let(s,mut p,mut c)=fixture();p.planar_patches.clear();c.cylinders.clear();
    let r=datum_candidates::discover(&s,&p,&c).unwrap();
    assert!(r.datum_candidates.is_empty());assert!(r.axial_targets.is_empty());
}
