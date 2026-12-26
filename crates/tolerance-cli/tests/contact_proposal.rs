use tolerance_assembly::{contact,proposal,radial};
use tolerance_drafton_bridge::exchange::Exchange;
fn scene()->tolerance_drafton_bridge::exchange::ValidatedScene{
    serde_json::from_str::<Exchange>(include_str!("../../../examples/assembly.exchange.json")).unwrap().validate().unwrap()
}
#[test]fn finite_contact_nominal_only_chain(){
    let scene=scene();
    let trim=serde_json::from_str::<contact::TrimInput>(include_str!("../../../examples/assembly.trim.json")).unwrap();
    let target=serde_json::from_str::<proposal::Target>(include_str!("../../../examples/assembly.target.json")).unwrap();
    let p=proposal::propose(&scene,&trim,&target).unwrap();
    assert_eq!(p.edges.len(),3);
    assert!((p.nominal_mm-30.).abs()<1e-10);
    assert!(p.edges.iter().all(|e|e.requires_user_confirmation));
    assert_eq!(p.edges[1].kind,"finite_planar_contact_candidate");
    let mut no_trim=trim;no_trim.planar_patches.clear();
    assert!(proposal::propose(&scene,&no_trim,&target).is_err());
}
#[test]fn radial_json_reference(){
    let scene=scene();
    let r=serde_json::from_str::<radial::RadialScenario>(include_str!("../../../examples/assembly.radial.json")).unwrap();
    let out=radial::evaluate(&scene,&r).unwrap();
    assert!((out.nominal_mm-0.1).abs()<1e-10);
    assert!((out.worst_max_mm-0.13).abs()<1e-10);
    assert!(out.predicted_yield.is_none());
}
