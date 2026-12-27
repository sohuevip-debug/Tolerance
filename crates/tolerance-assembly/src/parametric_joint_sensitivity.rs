//! Multi-target projection of the existing two-scale nonlinear sensitivity run.
//! Signed local linear screening only; no covariance or worst-case certificate.
use serde::{Deserialize,Serialize};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::parametric_sensitivity as sensitivity;
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub sensitivity:sensitivity::Scenario,
    /// Fraction of the largest stable in-target excursion used to mark
    /// candidates for further review; never automatically drops a variable.
    pub relative_screening_threshold:f64,
}
#[derive(Debug,Serialize)]
pub struct Column{
    pub variable_id:String,pub unit:String,pub signed_bounds:[f64;2],
    pub step:Option<f64>,pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Cell{
    pub variable_id:String,pub unit:String,pub bound_faces:Vec<FaceKey>,pub stable_slope_mm_per_unit:Option<f64>,
    pub raw_fine_slope_mm_per_unit:Option<f64>,pub fixed_pose_mm_per_unit:Option<f64>,
    pub reseating_mm_per_unit:Option<f64>,
    pub linearized_deviation_mm:Option<[f64;2]>,pub stable_excursion_mm:Option<f64>,
    pub fraction_of_largest_stable_excursion:Option<f64>,pub screening_status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Target{
    pub measurement_id:String,pub nominal_mm:f64,pub limits_mm:[f64;2],pub nominal_signed_margin_mm:f64,
    pub cells:Vec<Cell>,pub complete_stable_linearization:bool,
    pub local_linearized_range_mm:Option<[f64;2]>,
    pub local_box_projection_within_limits:Option<bool>,
}
#[derive(Debug,Serialize)]
pub struct Shared{
    pub a_measurement_id:String,pub b_measurement_id:String,
    pub common_screening_candidates:Vec<String>,
    pub same_sign_candidates:Vec<String>,pub opposing_sign_candidates:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub columns:Vec<Column>,pub targets:Vec<Target>,
    pub shared_candidates:Vec<Shared>,pub complete_stable_matrix:bool,pub local_scaled_matrix_rank:Option<usize>,
    pub sensitivity:sensitivity::Report,
}
pub fn evaluate(exchange:&Exchange,r:&Request)->Result<Report,String>{
    if !r.relative_screening_threshold.is_finite()||!(0.0..=1.0).contains(&r.relative_screening_threshold){
        return Err("invalid local sensitivity screening threshold".into())
    }
    let s=&r.sensitivity.model;let solved=sensitivity::evaluate(exchange,&r.sensitivity)?;
    let nominal=solved.baseline.measurements.as_ref().ok_or("missing nominal measurements")?;
    if nominal.len()!=s.measurements.len(){return Err("nominal target identity mismatch".into())}
    let columns:Vec<_>=s.variables.iter().map(|v|{
        let probe=solved.variables.iter().find(|q|q.variable_id==v.id);
        Column{variable_id:v.id.clone(),unit:v.unit.clone(),signed_bounds:[v.lower,v.upper],step:probe.map(|q|q.step),
            status:if v.lower==0.0&&v.upper==0.0{"fixed_zero_interval"}else if probe.is_some(){"probed"}else{"not_probed"}}
    }).collect();
    let mut targets=Vec::new();let mut matrix=Vec::new();
    for (j,m) in s.measurements.iter().enumerate(){
        let value=nominal[j].value_mm;if nominal[j].id!=m.id{return Err("sensitivity target identity mismatch".into())}
        let mut cells=Vec::new();let mut row=Vec::new();let mut complete=true;
        let mut lo=value;let mut hi=value;
        for v in &s.variables{
            let probe=solved.variables.iter().find(|q|q.variable_id==v.id);
            let q=probe.and_then(|q|q.slopes.iter().find(|x|x.measurement_id==m.id));
            let fixed=v.lower==0.0&&v.upper==0.0;
            let slope=q.filter(|q|q.scale_and_side_consistent==Some(true)&&!q.contact_window_state_changed&&!q.contact_active_state_changed)
                .and_then(|q|q.fine_mm_per_unit).filter(|x|x.is_finite());
            let interval=if fixed{Some([0.0,0.0])}else{slope.and_then(|x|{
                let a=x*v.lower;let b=x*v.upper;(a.is_finite()&&b.is_finite()).then_some([a.min(b),a.max(b)])
            })};
            let excursion=interval.map(|v|v[0].abs().max(v[1].abs()));
            if let Some([a,b])=interval{lo+=a;hi+=b;}else{complete=false;}
            // Scale columns by reviewed signed offset span, not unitless
            // raw derivatives of unlike units. Fixed columns contribute zero.
            row.push(if fixed{0.0}else{slope.unwrap_or(0.0)*(v.upper-v.lower)*0.5});
            cells.push(Cell{variable_id:v.id.clone(),unit:v.unit.clone(),bound_faces:s.bindings.iter().filter(|b|b.variable_id==v.id).map(|b|b.face.clone()).collect::<std::collections::BTreeSet<_>>().into_iter().collect(),stable_slope_mm_per_unit:slope,
                raw_fine_slope_mm_per_unit:q.and_then(|q|q.fine_mm_per_unit),
                fixed_pose_mm_per_unit:q.and_then(|q|q.fixed_pose_mm_per_unit),
                reseating_mm_per_unit:q.and_then(|q|q.reseating_component_mm_per_unit),
                linearized_deviation_mm:interval,stable_excursion_mm:excursion,fraction_of_largest_stable_excursion:None,
                screening_status:if fixed{"fixed_zero_interval"}else if q.is_none(){"not_probed"}else if excursion.is_some(){"stable_pending_screen"}
                    else{"unstable_or_unresolved_keep_for_review"}});
        }
        if !lo.is_finite()||!hi.is_finite()||row.iter().any(|x|!x.is_finite()){return Err("local sensitivity screening overflow".into())}
        let largest=cells.iter().filter_map(|c|c.stable_excursion_mm).fold(0.0_f64,f64::max);
        for c in &mut cells{
            if c.screening_status=="stable_pending_screen"{
                let x=c.stable_excursion_mm.unwrap_or(0.0);
                let relative=if largest>0.0{x/largest}else{0.0};
                c.fraction_of_largest_stable_excursion=Some(relative);
                c.screening_status=if x>0.0&&relative>=r.relative_screening_threshold{"candidate_for_review"}else{"low_local_excursion_not_excluded"};
            }
        }
        matrix.push(row);
        targets.push(Target{measurement_id:m.id.clone(),nominal_mm:value,limits_mm:m.limits_mm,
            nominal_signed_margin_mm:(value-m.limits_mm[0]).min(m.limits_mm[1]-value),
            cells,complete_stable_linearization:complete,local_linearized_range_mm:complete.then_some([lo,hi]),
            local_box_projection_within_limits:complete.then_some(lo>=m.limits_mm[0]&&hi<=m.limits_mm[1])});
    }
    let mut shared_candidates=Vec::new();
    for i in 0..targets.len(){for j in i+1..targets.len(){
        let a=&targets[i];let b=&targets[j];let mut common=Vec::new();let mut same=Vec::new();let mut opposing=Vec::new();
        for (x,y) in a.cells.iter().zip(&b.cells){
            if x.screening_status=="candidate_for_review"&&y.screening_status=="candidate_for_review"{
                common.push(x.variable_id.clone());
                if let (Some(p),Some(q))=(x.stable_slope_mm_per_unit,y.stable_slope_mm_per_unit){
                    if p.signum()==q.signum(){same.push(x.variable_id.clone())}else{opposing.push(x.variable_id.clone())}
                }
            }
        }
        if !common.is_empty(){shared_candidates.push(Shared{a_measurement_id:a.measurement_id.clone(),b_measurement_id:b.measurement_id.clone(),
            common_screening_candidates:common,same_sign_candidates:same,opposing_sign_candidates:opposing});}
    }}
    let complete=targets.iter().all(|t|t.complete_stable_linearization);
    let local_scaled_matrix_rank=if complete{Some(crate::mobility::rank(&matrix)?)}else{None};
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Local two-scale nonlinear manufacturing sensitivity, screened by each variable's reviewed signed interval. Unknown derivatives remain absent; complete linear box projections are diagnostic only and cannot bound nonlinear errors. Shared signs refer to measured value, not quality improvement or process correlation. No variable is automatically excluded.",
        columns,targets,shared_candidates,complete_stable_matrix:complete,local_scaled_matrix_rank,sensitivity:solved})
}
