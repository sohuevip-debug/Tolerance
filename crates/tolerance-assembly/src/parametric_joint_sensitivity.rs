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
    pub local_linearized_lower_margin_mm:Option<f64>,pub local_linearized_upper_margin_mm:Option<f64>,
    pub controlling_local_limit:Option<&'static str>,
    pub local_minimum_corner:Option<Vec<f64>>,pub local_maximum_corner:Option<Vec<f64>>,
}
#[derive(Debug,Serialize)]
pub struct Shared{
    pub a_measurement_id:String,pub b_measurement_id:String,
    pub common_screening_candidates:Vec<String>,
    pub same_sign_candidates:Vec<String>,pub opposing_sign_candidates:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct CornerCoupling{
    pub a_measurement_id:String,pub b_measurement_id:String,
    pub a_controlling_limit:&'static str,pub b_controlling_limit:&'static str,
    pub shared_nonzero_stable_variable_ids:Vec<String>,pub same_controlling_endpoint_ids:Vec<String>,
    pub opposing_controlling_endpoint_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct VariablePriority{
    pub variable_id:String,pub unit:String,pub signed_bounds:[f64;2],
    pub bound_faces:Vec<FaceKey>,pub stable_or_fixed_target_count:usize,
    pub candidate_target_ids:Vec<String>,pub unresolved_target_ids:Vec<String>,
    pub max_stable_excursion_mm:Option<f64>,
    pub max_relative_excursion:Option<f64>,
    pub nominal_margin_consumption_target_ids:Vec<String>,
    pub review_status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub columns:Vec<Column>,pub targets:Vec<Target>,
    pub shared_candidates:Vec<Shared>,pub complete_stable_matrix:bool,pub local_scaled_matrix_rank:Option<usize>,
    pub controlling_corner_couplings:Vec<CornerCoupling>,pub all_local_linearized_box_projections_within_limits:Option<bool>,
    pub sensitivity:sensitivity::Report,
    pub variable_priorities:Vec<VariablePriority>,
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
        let mut lo=value;let mut hi=value;let mut low_corner=Vec::new();let mut high_corner=Vec::new();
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
            // Extremizing endpoints of this local affine row only.
            let (min_x,max_x)=if fixed{(0.,0.)}else{match slope{
                Some(q) if q > 0.0 => (v.lower,v.upper),
                Some(q) if q < 0.0 => (v.upper,v.lower),
                _=>(0.,0.),
            }};
            low_corner.push(min_x);high_corner.push(max_x);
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
        let (low_margin,high_margin)=(lo-m.limits_mm[0],m.limits_mm[1]-hi);
        if !low_margin.is_finite()||!high_margin.is_finite(){return Err("linearized limit margin overflow".into())}
        let controlling=if low_margin<high_margin{"lower"}else if high_margin<low_margin{"upper"}else{"tie"};
        targets.push(Target{measurement_id:m.id.clone(),nominal_mm:value,limits_mm:m.limits_mm,
            nominal_signed_margin_mm:(value-m.limits_mm[0]).min(m.limits_mm[1]-value),
            cells,complete_stable_linearization:complete,local_linearized_range_mm:complete.then_some([lo,hi]),
            local_box_projection_within_limits:complete.then_some(lo>=m.limits_mm[0]&&hi<=m.limits_mm[1]),
            local_linearized_lower_margin_mm:complete.then_some(low_margin),local_linearized_upper_margin_mm:complete.then_some(high_margin),
            controlling_local_limit:complete.then_some(controlling),local_minimum_corner:complete.then_some(low_corner),local_maximum_corner:complete.then_some(high_corner)});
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
    // Complete stable rows only. Equal controlling margins stay ambiguous.
    // Include stable nonzero variables below the review-screening threshold.
    fn controlling_corner(t:&Target)->Option<&Vec<f64>>{match t.controlling_local_limit{
        Some("lower")=>t.local_minimum_corner.as_ref(),Some("upper")=>t.local_maximum_corner.as_ref(),_=>None,
    }}
    let mut corner_couplings=Vec::new();
    for i in 0..targets.len(){for j in i+1..targets.len(){
        let (a,b)=(&targets[i],&targets[j]);
        let (Some(ac),Some(bc))=(controlling_corner(a),controlling_corner(b))else{continue};
        let mut shared=Vec::new();let mut same=Vec::new();let mut opposing=Vec::new();
        for (k,(x,y)) in a.cells.iter().zip(&b.cells).enumerate(){
            if x.stable_excursion_mm.is_some_and(|v|v>0.)&&y.stable_excursion_mm.is_some_and(|v|v>0.){
                shared.push(x.variable_id.clone());
                if ac[k]==bc[k]{same.push(x.variable_id.clone())}else{opposing.push(x.variable_id.clone())}
            }
        }
        if !shared.is_empty(){
            corner_couplings.push(CornerCoupling{a_measurement_id:a.measurement_id.clone(),b_measurement_id:b.measurement_id.clone(),
                a_controlling_limit:a.controlling_local_limit.unwrap_or("tie"),b_controlling_limit:b.controlling_local_limit.unwrap_or("tie"),
                shared_nonzero_stable_variable_ids:shared,same_controlling_endpoint_ids:same,opposing_controlling_endpoint_ids:opposing});
        }
    }}
    // Aggregate per-variable evidence across targets without summing relative
    // scores from different functional dimensions. Unknown rows never rank as zero.
    let mut variable_priorities=Vec::with_capacity(columns.len());
    for (k,col) in columns.iter().enumerate(){
        let mut stable_count=0;let mut candidate=Vec::new();let mut unresolved=Vec::new();
        let mut margin_targets=Vec::new();let mut maximum:Option<f64>=None;let mut relative:Option<f64>=None;
        for t in &targets{
            let c=&t.cells[k];
            if c.screening_status=="candidate_for_review"{candidate.push(t.measurement_id.clone());}
            if let Some(x)=c.stable_excursion_mm{
                stable_count+=1;maximum=Some(maximum.map_or(x,|v|v.max(x)));
                if let Some(q)=c.fraction_of_largest_stable_excursion{relative=Some(relative.map_or(q,|v|v.max(q)));}
                // Does this single stable affine term consume the entire
                // nonnegative nominal margin on either side?
                if let Some([lo,hi])=c.linearized_deviation_mm{
                    let lower=t.nominal_mm-t.limits_mm[0];let upper=t.limits_mm[1]-t.nominal_mm;
                    if (lower>=0.0&&lo<0.0&&-lo>=lower)||(upper>=0.0&&hi>0.0&&hi>=upper){
                        margin_targets.push(t.measurement_id.clone());
                    }
                }
            }else{unresolved.push(t.measurement_id.clone());}
        }
        let fixed=col.signed_bounds==[0.0,0.0];
        let review_status=if fixed{"fixed_zero_interval"}else if !margin_targets.is_empty(){"local_margin_consumption_review"}
            else if !unresolved.is_empty(){"incomplete_keep_for_review"}
            else if !candidate.is_empty(){"screened_candidate_for_review"}
            else{"low_local_excursion_not_excluded"};
        let faces=s.bindings.iter().filter(|b|b.variable_id==col.variable_id).map(|b|b.face.clone()).collect::<std::collections::BTreeSet<_>>().into_iter().collect();
        variable_priorities.push(VariablePriority{variable_id:col.variable_id.clone(),unit:col.unit.clone(),signed_bounds:col.signed_bounds,
            bound_faces:faces,stable_or_fixed_target_count:stable_count,candidate_target_ids:candidate,unresolved_target_ids:unresolved,
            max_stable_excursion_mm:maximum,max_relative_excursion:relative,nominal_margin_consumption_target_ids:margin_targets,review_status});
    }
    // Priority evidence is diagnostic only. Model variable order is preserved
    // in columns/cells and in all numerical vectors.
    fn priority_rank(status:&str)->usize{match status{
        "local_margin_consumption_review"=>0,"incomplete_keep_for_review"=>1,
        "screened_candidate_for_review"=>2,"low_local_excursion_not_excluded"=>3,_=>4,
    }}
    variable_priorities.sort_by(|a,b|priority_rank(a.review_status).cmp(&priority_rank(b.review_status))
        .then(b.nominal_margin_consumption_target_ids.len().cmp(&a.nominal_margin_consumption_target_ids.len()))
        .then(b.unresolved_target_ids.len().cmp(&a.unresolved_target_ids.len()))
        .then(b.candidate_target_ids.len().cmp(&a.candidate_target_ids.len()))
        .then(b.max_relative_excursion.unwrap_or(0.0).total_cmp(&a.max_relative_excursion.unwrap_or(0.0)))
        .then(a.variable_id.cmp(&b.variable_id)));
    let complete=targets.iter().all(|t|t.complete_stable_linearization);
    let joint_projection=if targets.iter().any(|t|t.local_box_projection_within_limits==Some(false)){Some(false)}else if complete{Some(true)}else{None};
    let local_scaled_matrix_rank=if complete{Some(crate::mobility::rank(&matrix)?)}else{None};
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Local two-scale nonlinear manufacturing sensitivity, screened by each variable's reviewed signed interval. Unknown derivatives remain absent; complete linear box projections are diagnostic only and cannot bound nonlinear errors. Shared signs refer to measured value, not quality improvement or process correlation. Controlling local corners describe only complete affine rows and may not be the true nonlinear extrema. Variable review priorities preserve missing target evidence and single-term nominal margin consumption; they are not a variance allocation. No variable is automatically excluded.",
        columns,targets,shared_candidates,complete_stable_matrix:complete,local_scaled_matrix_rank,controlling_corner_couplings:corner_couplings,all_local_linearized_box_projections_within_limits:joint_projection,sensitivity:solved,variable_priorities})
}
