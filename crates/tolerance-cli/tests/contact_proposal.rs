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

#[test]fn finite_cylindrical_fit_and_disjoint_rejection(){
    use tolerance_assembly::fit;
    let scene=scene();
    let mut input=serde_json::from_str::<fit::CylinderTrimInput>(include_str!("../../../examples/assembly.cylinders.json")).unwrap();
    let r=fit::discover(&scene,&input,fit::FitPolicy::default()).unwrap();
    assert_eq!(r.candidates.len(),1);
    assert!((r.candidates[0].axial_overlap_mm-2.).abs()<1e-10);
    assert!((r.candidates[0].nominal_radial_clearance_mm-0.1).abs()<1e-10);
    assert!(r.candidates[0].requires_engineering_confirmation);
    input.cylinders[1].axis_endpoints_mm=[[0.,0.,10.],[0.,0.,12.]];
    assert!(fit::discover(&scene,&input,fit::FitPolicy::default()).unwrap().candidates.is_empty());
    input.cylinders[1].axis_endpoints_mm=[[0.,0.,8.],[0.,0.,12.]];
    input.cylinders[1].material_side=fit::MaterialSide::OutsideRadius;
    assert!(fit::discover(&scene,&input,fit::FitPolicy::default()).unwrap().candidates.is_empty());
    input.cylinders[1].material_side=fit::MaterialSide::InsideRadius;
    input.cylinders[1].exact_full_band=false;
    assert_eq!(fit::discover(&scene,&input,fit::FitPolicy::default()).unwrap().skipped_unsupported,1);
}
