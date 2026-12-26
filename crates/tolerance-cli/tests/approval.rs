use tolerance_assembly::{approval,catalog,contact,proposal};
use tolerance_drafton_bridge::exchange::Exchange;
fn fixture()->(tolerance_drafton_bridge::exchange::ValidatedScene,contact::TrimInput,proposal::Target,catalog::Catalog,catalog::Context,approval::Approval){
    (serde_json::from_str::<Exchange>(include_str!("../../../examples/assembly.exchange.json")).unwrap().validate().unwrap(),
    serde_json::from_str(include_str!("../../../examples/assembly.trim.json")).unwrap(),
    serde_json::from_str(include_str!("../../../examples/assembly.target.json")).unwrap(),
    serde_json::from_str(include_str!("../../../examples/catalog.synthetic.json")).unwrap(),
    serde_json::from_str(include_str!("../../../examples/assembly.process-context.json")).unwrap(),
    serde_json::from_str(include_str!("../../../examples/assembly.approval.json")).unwrap())
}
#[test]fn catalog_confirmation_to_interval(){
    let(s,t,g,c,x,a)=fixture();let r=approval::evaluate(&s,&t,&g,&c,&x,&a).unwrap();
    assert_eq!(r.nominal_mm,30.);assert!((r.worst_min_mm-29.83).abs()<1e-10);assert!((r.worst_max_mm-30.24).abs()<1e-10);
    assert!(r.worst_case_pass);assert_eq!(r.edges.len(),3);
}
#[test]fn rejects_stale_or_incomplete_approval(){
    let(s,t,g,c,x,mut a)=fixture();a.edges[0].confirmed=false;assert!(approval::evaluate(&s,&t,&g,&c,&x,&a).is_err());
    a.edges[0].confirmed=true;a.edges[0].lower_deviation_mm=-0.9;assert!(approval::evaluate(&s,&t,&g,&c,&x,&a).is_err());
    a.edges[0].lower_deviation_mm=-0.05;a.edges.pop();assert!(approval::evaluate(&s,&t,&g,&c,&x,&a).is_err());
}
#[test]fn rejects_contact_catalog_and_wrong_revision(){
    let(s,t,g,c,x,mut a)=fixture();a.catalog_revision="old".into();assert!(approval::evaluate(&s,&t,&g,&c,&x,&a).is_err());
    a.catalog_revision="1".into();a.edges[1].origin=approval::Origin::Catalog{rule_id:"demo-0-10".into(),source:"Synthetic regression only; not ISO/GB/ASME".into()};
    assert!(approval::evaluate(&s,&t,&g,&c,&x,&a).is_err());
}
