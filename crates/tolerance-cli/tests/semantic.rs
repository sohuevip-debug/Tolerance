use tolerance_assembly::{contact,fit,semantic};
use tolerance_drafton_bridge::exchange::Exchange;
fn batch()->semantic::FeatureBatch{
    let scene=serde_json::from_str::<Exchange>(include_str!("../../../examples/assembly.exchange.json")).unwrap().validate().unwrap();
    let p:contact::TrimInput=serde_json::from_str(include_str!("../../../examples/assembly.trim.json")).unwrap();
    let c:fit::CylinderTrimInput=serde_json::from_str(include_str!("../../../examples/assembly.cylinders.json")).unwrap();
    semantic::features(&scene,&p,&c,10.).unwrap()
}
fn model()->semantic::LinearRanker{
    serde_json::from_str(include_str!("../../../examples/assembly.semantic-test-model.json")).unwrap()
}
#[test]fn feature_contract_and_rank_with_abstention(){
    let b=batch();assert_eq!(b.rows.len(),2);assert_eq!(b.feature_names.len(),8);
    let r=semantic::rank(b,&model()).unwrap();
    assert_eq!(r.candidates[0].candidate.relation_kind,"finite_cylindrical_fit_hole_then_shaft");
    assert!(!r.candidates[0].abstained);assert!(r.candidates[1].abstained);
    assert!(r.candidates.iter().all(|c|c.requires_engineering_confirmation));
}
#[test]fn invalid_model_schema_and_scale_rejected(){
    let mut m=model();m.feature_schema="unknown".into();
    assert!(semantic::rank(batch(),&m).is_err());
    m.feature_schema=semantic::FEATURE_SCHEMA.into();m.reference_length_mm=1.;
    assert!(semantic::rank(batch(),&m).is_err());
}
