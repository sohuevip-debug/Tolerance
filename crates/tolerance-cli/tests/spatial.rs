use tolerance_assembly::spatial;
use tolerance_drafton_bridge::exchange::Exchange;
fn fixture()->(tolerance_drafton_bridge::exchange::ValidatedScene,spatial::Scenario){
    (serde_json::from_str::<Exchange>(include_str!("../../../examples/assembly.exchange.json")).unwrap().validate().unwrap(),
    serde_json::from_str(include_str!("../../../examples/assembly.sdt.json")).unwrap())
}
#[test]fn sdt_lever_arm_and_correlated_covariance(){
    let (s,q)=fixture();let r=spatial::evaluate(&s,&q).unwrap();
    assert_eq!(r.jacobian_mm_per_unit,vec![vec![1.,10.],vec![1.,0.]]);
    assert!((r.outputs[0].worst_max_mm-0.11).abs()<1e-12);
    let c=r.covariance_mm2.unwrap();
    assert!((c[0][0]-0.000999).abs()<1e-12);
    assert!((c[0][1]-0.000945).abs()<1e-12);
    let sample=r.joint_sampling.unwrap();assert!(sample.joint_yield>0.99);
    assert_eq!(sample.accepted,spatial::evaluate(&s,&q).unwrap().joint_sampling.unwrap().accepted);
}
#[test]fn rejects_stale_and_off_surface(){
    let(s,mut q)=fixture();q.document_key="stale".into();assert!(spatial::evaluate(&s,&q).is_err());
    q.document_key=s.document_key.clone();q.model.measurements[0].point_b_mm[2]+=1.;assert!(spatial::evaluate(&s,&q).is_err());
}
#[test]fn no_gaussian_means_no_statistics_and_shared_motion_cancels(){
    let(s,mut q)=fixture();q.model.gaussian=None;
    let e=&mut q.model.measurements[0].effects;
    e.push(tolerance_core::sdt::Effect{variable_id:"shift-y".into(),endpoint:tolerance_core::sdt::Endpoint::A,pivot_mm:[0.;3],translation_mm_per_unit:[1.,1.,0.],rotation_rad_per_unit:[0.;3]});
    let r=spatial::evaluate(&s,&q).unwrap();assert_eq!(r.jacobian_mm_per_unit[0],vec![0.,10.]);
    assert!(r.covariance_mm2.is_none());assert!(r.outputs[0].marginal_gaussian_yield.is_none());
}
#[test]fn invalid_correlation_and_large_rotation_rejected(){
    let(s,mut q)=fixture();q.model.gaussian.as_mut().unwrap().correlation[0][1]=1.1;assert!(spatial::evaluate(&s,&q).is_err());
    q.model.gaussian=None;q.model.variables[1].upper=0.1;assert!(spatial::evaluate(&s,&q).is_err());
}
#[test]fn perfectly_correlated_process_is_supported(){
    let(s,mut q)=fixture();q.model.gaussian.as_mut().unwrap().correlation=vec![vec![1.,1.],vec![1.,1.]];
    let r=spatial::evaluate(&s,&q).unwrap();assert!((r.outputs[0].sigma_mm.unwrap()-0.033).abs()<1e-12);
}
