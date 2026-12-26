use tolerance_assembly::{contact,fit,mobility};
use tolerance_drafton_bridge::exchange::{Exchange,ValidatedScene};
fn fixture()->(ValidatedScene,contact::TrimInput,fit::CylinderTrimInput,mobility::MobilityScenario){
    let scene=serde_json::from_str::<Exchange>(include_str!("../../../examples/assembly.exchange.json")).unwrap().validate().unwrap();
    (scene,serde_json::from_str(include_str!("../../../examples/assembly.trim.json")).unwrap(),
    serde_json::from_str(include_str!("../../../examples/assembly.cylinders.json")).unwrap(),
    serde_json::from_str(include_str!("../../../examples/assembly.mobility.json")).unwrap())
}
#[test]fn plane_and_cylinder_rank(){
    let(s,p,c,m)=fixture();let r=mobility::evaluate(&s,&p,&c,&m).unwrap();
    assert_eq!(r.free_rigid_body_dof_before_mates,6);assert_eq!(r.constraint_rows,7);
    assert_eq!(r.independent_constraint_rank,5);assert_eq!(r.remaining_infinitesimal_dof,1);
    assert_eq!(r.redundant_constraint_rows,2);
}
#[test]fn single_mate_and_no_mates(){
    let(s,p,c,mut m)=fixture();let plane=m.mates.remove(0);
    assert_eq!(mobility::evaluate(&s,&p,&c,&m).unwrap().remaining_infinitesimal_dof,2);
    m.mates=vec![plane];
    assert_eq!(mobility::evaluate(&s,&p,&c,&m).unwrap().remaining_infinitesimal_dof,3);
    m.mates.clear();
    assert_eq!(mobility::evaluate(&s,&p,&c,&m).unwrap().remaining_infinitesimal_dof,6);
}
#[test]fn missing_confirmation_and_evidence_rejected(){
    let(s,mut p,c,mut m)=fixture();m.mates[0].confirmed_ideal_bilateral=false;
    assert!(mobility::evaluate(&s,&p,&c,&m).is_err());
    m.mates[0].confirmed_ideal_bilateral=true;p.planar_patches.clear();
    assert!(mobility::evaluate(&s,&p,&c,&m).is_err());
}
#[test]fn reference_origin_and_fixed_body_swap(){
    let(s,p,c,mut m)=fixture();m.reference_origin_mm=[1000.,-23.,18.];m.reference_length_mm=45.;
    m.fixed_occurrences=vec!["B".into()];
    assert_eq!(mobility::evaluate(&s,&p,&c,&m).unwrap().remaining_infinitesimal_dof,1);
    m.fixed_occurrences.clear();assert!(mobility::evaluate(&s,&p,&c,&m).is_err());
}
#[test]fn duplicate_mate_rejected(){
    let(s,p,c,mut m)=fixture();let first=m.mates[0].clone();m.mates.push(first);
    assert!(mobility::evaluate(&s,&p,&c,&m).is_err());
}
