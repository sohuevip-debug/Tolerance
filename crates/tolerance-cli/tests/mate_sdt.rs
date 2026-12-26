use tolerance_assembly::{contact,fit,mate_sdt};
use tolerance_drafton_bridge::exchange::{Exchange,ValidatedScene};
fn fixture()->(ValidatedScene,contact::TrimInput,fit::CylinderTrimInput,mate_sdt::Scenario){
    (serde_json::from_str::<Exchange>(include_str!("../../../examples/assembly.exchange.json")).unwrap().validate().unwrap(),
     serde_json::from_str(include_str!("../../../examples/assembly.trim.json")).unwrap(),
     serde_json::from_str(include_str!("../../../examples/assembly.cylinders.json")).unwrap(),
     serde_json::from_str(include_str!("../../../examples/assembly.mate-sdt.json")).unwrap())
}
#[test]fn automatic_axial_and_radial_sensitivity(){
    let(s,p,c,q)=fixture();let r=mate_sdt::evaluate(&s,&p,&c,q).unwrap();
    assert_eq!(r.constraints.mobility.remaining_infinitesimal_dof,1);
    assert_eq!(r.analysis.jacobian_mm_per_unit,vec![vec![1.,0.],vec![0.,1.]]);
    assert!((r.analysis.outputs[0].worst_min_mm-29.95).abs()<1e-12);
    assert!((r.analysis.outputs[0].worst_max_mm-30.07).abs()<1e-12);
    assert!(r.analysis.covariance_mm2.is_none());
}
#[test]fn off_axis_measurement_in_free_direction_rejected(){
    let(s,p,c,mut q)=fixture();q.measurements[1].point_b_mm=[10.,0.,30.];
    assert!(mate_sdt::evaluate(&s,&p,&c,q).unwrap_err().contains("uncontrolled free motion"));
}
#[test]fn contradictory_rotation_rejected(){
    let(s,p,c,mut q)=fixture();q.inputs[0].channels[0].row_id="mate-0:u_rotation".into();
    q.inputs[0].channels[0].rhs_unit="rad".into();
    assert!(mate_sdt::evaluate(&s,&p,&c,q).unwrap_err().contains("inconsistent"));
}
#[test]fn unit_mismatch_and_missing_ideal_assumption_rejected(){
    let(s,p,c,mut q)=fixture();q.inputs[0].channels[0].rhs_unit="rad".into();assert!(mate_sdt::evaluate(&s,&p,&c,q).is_err());
    let(s,p,c,mut q)=fixture();q.unassigned_rows_are_ideal=false;assert!(mate_sdt::evaluate(&s,&p,&c,q).is_err());
}
