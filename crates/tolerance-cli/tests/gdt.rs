use tolerance_assembly::gdt;
use tolerance_drafton_bridge::exchange::Exchange;
fn fixture()->(tolerance_drafton_bridge::exchange::ValidatedScene,gdt::Scenario){
    (serde_json::from_str::<Exchange>(include_str!("../../../examples/gdt.exchange.json")).unwrap().validate().unwrap(),
    serde_json::from_str(include_str!("../../../examples/gdt.scenario.json")).unwrap())
}
#[test]fn nominal_frame_and_zone_examples(){
    let(s,q)=fixture();let r=gdt::evaluate(&s,&q).unwrap();
    assert_eq!(r.frame.origin_mm,[0.;3]);assert_eq!(r.frame.z,[0.,0.,1.]);
    assert!(r.results[0].observed_zone_pass);assert!(!r.results[1].observed_zone_pass);
    assert!(r.results[2].observed_zone_pass);assert!(r.results[3].observed_zone_pass);
    assert!((r.results[3].deviation_mm-0.14).abs()<1e-12);
    assert!((r.results[3].bonus_mm-0.1).abs()<1e-12);
}
#[test]fn invalid_nominal_frame_and_stale_revision_fail(){
    let(s,mut q)=fixture();q.datum.tertiary.reverse_normal=true;assert!(gdt::evaluate(&s,&q).is_err());
    q.datum.tertiary.reverse_normal=false;q.document_key="stale".into();assert!(gdt::evaluate(&s,&q).is_err());
}
#[test]fn out_of_size_fails_even_when_zone_small(){
    let(s,mut q)=fixture();
    let gdt::Zone::AxisPosition{bonus,..}=&mut q.checks[3].zone else{panic!()};
    bonus.as_mut().unwrap().observed_size_mm=10.3;
    q.checks[3].tolerance_mm=1.;
    let r=gdt::evaluate(&s,&q).unwrap();assert_eq!(r.results[3].size_in_limits,Some(false));assert!(!r.results[3].observed_zone_pass);
}
