//! Local re-solved manufacturing sensitivities and mixed interactions.
//! Diagnostic contact-graph paths are topological, not a causal allocation.
//! Finite differences do not certify uniqueness, differentiability or bounds.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet,VecDeque};
use tolerance_drafton_bridge::exchange::Exchange;
use crate::parametric_propagation::{self as propagation,Model,CaseReport,Value};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Step{pub variable_id:String,pub step:f64}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Interaction{pub a:String,pub b:String}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub model:propagation::Scenario,
    pub steps:Vec<Step>,
    #[serde(default)]pub interactions:Vec<Interaction>,
    pub slope_relative_tolerance:f64,
    pub slope_absolute_tolerance:f64,
}
#[derive(Debug,Serialize)]
pub struct ContactPath{
    pub source_occurrence:String,pub target_occurrence:String,
    pub shortest_contact_ids:Option<Vec<String>>,
    pub alternative_contact_path:bool,
}
#[derive(Debug,Serialize)]
pub struct Graph{
    pub occurrences:usize,pub distinct_body_pairs:usize,pub components:usize,pub cycle_rank:usize,
    pub contact_rows:usize,
}
#[derive(Debug,Serialize)]
pub struct Slope{
    pub measurement_id:String,pub nominal_mm:f64,
    pub coarse_mm_per_unit:Option<f64>,pub fine_mm_per_unit:Option<f64>,
    pub negative_side_mm_per_unit:Option<f64>,pub positive_side_mm_per_unit:Option<f64>,
    pub fixed_pose_mm_per_unit:Option<f64>,pub reseating_component_mm_per_unit:Option<f64>,
    pub scale_and_side_consistent:Option<bool>,pub contact_window_state_changed:bool,pub contact_active_state_changed:bool,
    pub one_sided_scale_consistent:Option<bool>,pub inner_one_sided_mm_per_unit:Option<f64>,pub outer_one_sided_mm_per_unit:Option<f64>,
}
impl Slope{
    /// Same observed contact state and adequate local finite-difference
    /// evidence on the admissible domain, not a globally valid derivative.
    pub(crate) fn qualified_local_slope(&self)->Option<f64>{
        if self.contact_window_state_changed||self.contact_active_state_changed{return None}
        if self.scale_and_side_consistent!=Some(true)&&self.one_sided_scale_consistent!=Some(true){return None}
        self.fine_mm_per_unit.filter(|v|v.is_finite())
    }
}
#[derive(Debug,Serialize)]
pub struct VariableReport{
    pub variable_id:String,pub unit:String,pub step:f64,pub paths:Vec<ContactPath>,
    pub slopes:Vec<Slope>,pub cases:Vec<CaseReport>,
    pub sampling_scheme:&'static str,pub signed_probe_offsets:Vec<f64>,
}
#[derive(Debug,Serialize)]
pub struct MixedSlope{
    pub measurement_id:String,pub mixed_mm_per_unit_product:Option<f64>,
    pub positive_corner_additivity_residual_mm:Option<f64>,
    /// Corner order: low/low, low/high, high/low, high/high, in signed offsets.
    /// Raw observed residuals, not a bound.
    pub corner_additivity_residuals_mm:[Option<f64>;4],
    pub maximum_observed_abs_additivity_residual_mm:Option<f64>,
    pub resolved_corner_count:usize,pub stable_contact_branch:bool,
    pub stable_mixed_mm_per_unit_product:Option<f64>,pub interaction_status:&'static str,
    pub fine_mixed_mm_per_unit_product:Option<f64>,pub fine_corner_additivity_residuals_mm:Option<[Option<f64>;4]>,
    pub two_scale_consistent:Option<bool>,pub two_scale_qualified_mixed_mm_per_unit_product:Option<f64>,
    pub refinement_status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct InteractionReport{pub a:String,pub b:String,pub slopes:Vec<MixedSlope>,pub cases:Vec<CaseReport>,
    pub corner_offsets:[[f64;2];4],pub a_sampling_scheme:&'static str,pub b_sampling_scheme:&'static str,
    pub contact_window_state_changed:bool,pub contact_active_state_changed:bool,
    pub fine_corner_offsets:Option<[[f64;2];4]>,pub fine_cases:Vec<CaseReport>,
    pub fine_contact_window_state_changed:Option<bool>,pub fine_contact_active_state_changed:Option<bool>}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub graph:Graph,
    pub baseline:CaseReport,pub variables:Vec<VariableReport>,pub interactions:Vec<InteractionReport>,
    pub refined_interaction_count:usize,pub planned_solves_including_retry:usize,
}
type Adj=BTreeMap<String,Vec<(String,String)>>;
fn graph(s:&propagation::Scenario)->(Adj,Graph){
    let mut adj:Adj=s.assembly.parts.iter().map(|p|(p.occurrence_key.clone(),vec![])).collect();
    let mut pairs=BTreeSet::new();
    for m in &s.assembly.mates{
        let a=&m.a.face.occurrence_key;let b=&m.b.face.occurrence_key;
        let p=if a<b{(a.clone(),b.clone())}else{(b.clone(),a.clone())};
        if !pairs.insert(p){continue}
        adj.entry(a.clone()).or_default().push((b.clone(),m.id.clone()));
        adj.entry(b.clone()).or_default().push((a.clone(),m.id.clone()));
    }
    let mut seen=BTreeSet::new();let mut components=0;
    for k in adj.keys(){if seen.insert(k.clone()){
        components+=1;let mut stack=vec![k.clone()];
        while let Some(a)=stack.pop(){for (b,_) in &adj[&a]{if seen.insert(b.clone()){stack.push(b.clone())}}}
    }}
    let n=adj.len();let e=pairs.len();
    (adj,Graph{occurrences:n,distinct_body_pairs:e,components,cycle_rank:e.saturating_add(components).saturating_sub(n),contact_rows:s.assembly.mates.len()})
}
fn path(adj:&Adj,a:&str,b:&str,excluded:Option<&str>)->Option<Vec<String>>{
    if a==b{return Some(vec![])}
    let mut q=VecDeque::from([(a.to_owned(),Vec::<String>::new())]);let mut seen=BTreeSet::from([a.to_owned()]);
    while let Some((k,p))=q.pop_front(){
        for (next,id) in adj.get(&k)?{
            if excluded==Some(id.as_str())||!seen.insert(next.clone()){continue}
            let mut v=p.clone();v.push(id.clone());
            if next==b{return Some(v)}q.push_back((next.clone(),v));
        }
    }None
}
fn paths(adj:&Adj,s:&propagation::Scenario,id:&str)->Vec<ContactPath>{
    let sources:BTreeSet<_>=s.bindings.iter().filter(|b|b.variable_id==id).map(|b|b.face.occurrence_key.clone()).collect();
    let targets:BTreeSet<_>=s.measurements.iter().flat_map(|m|[m.a.face.occurrence_key.clone(),m.b.face.occurrence_key.clone()]).collect();
    let mut out=Vec::new();
    for a in &sources{for b in &targets{
        let p=path(adj,a,b,None);
        let alternative=p.as_ref().is_some_and(|p|p.iter().any(|id|path(adj,a,b,Some(id)).is_some()));
        out.push(ContactPath{source_occurrence:a.clone(),target_occurrence:b.clone(),shortest_contact_ids:p,alternative_contact_path:alternative});
    }}
    out
}
fn measurement(r:&CaseReport,i:usize)->Option<f64>{r.measurements.as_ref().and_then(|v|v.get(i)).map(|v|v.value_mm)}
fn changed(r:&CaseReport,base:&CaseReport)->bool{
    match (&r.solution,&base.solution){
        (Some(a),Some(b))=>a.mates.len()!=b.mates.len()||a.mates.iter().zip(&b.mates).any(|(a,b)|
            a.id!=b.id||a.a_window_limit_reached!=b.a_window_limit_reached||a.b_window_limit_reached!=b.b_window_limit_reached),
        _=>true,
    }
}
// A change in a near-active inequality can change the local reseating branch
// even when UV window flags remain unchanged. This is a diagnostic, not a
// contact solver or a certified active-set classification.
fn active_changed(r:&CaseReport,base:&CaseReport,s:&propagation::Scenario)->bool{
    use crate::parametric_constraints::ContactKind;
    let (Some(a),Some(b))=(&r.solution,&base.solution)else{return true};
    if a.mates.len()!=s.assembly.mates.len()||b.mates.len()!=a.mates.len(){return true}
    let t=s.assembly.residual_mm;
    let state=|m:&crate::parametric_pose::Mate,v:&crate::parametric_pose::MateResult|{
        let mut out=vec![];
        match &m.kind{
            ContactKind::Bilateral{allowed_gap_mm:[lo,hi]} if lo!=hi=>{
                out.push(v.signed_gap_mm-*lo<=t);out.push(*hi-v.signed_gap_mm<=t);
            }
            ContactKind::Unilateral{minimum_gap_mm:lo}=>out.push(v.signed_gap_mm-*lo<=t),
            _=>{}
        }
        if m.max_tangential_mm>0.0{out.push(m.max_tangential_mm-v.tangential_offset_mm<=t);}
        if m.max_opposition_rad>0.0{
            out.push(2.0*((m.max_opposition_rad*0.5).sin()-(v.opposition_error_rad*0.5).sin())*s.assembly.rotation_scale_mm<=t);
        }
        out.push(m.max_pair_distance_mm-v.pair_distance_mm<=t);out
    };
    a.mates.iter().zip(&b.mates).zip(&s.assembly.mates).any(|((x,y),m)|
        x.id!=m.id||y.id!=m.id||state(m,x)!=state(m,y))
}
fn slope(a:Option<f64>,b:Option<f64>,h:f64)->Option<f64>{if !h.is_finite()||h==0.0{return None}let v=(a?-b?)/h;v.is_finite().then_some(v)}
fn direct(v:&Option<Vec<Value>>,i:usize)->Option<f64>{v.as_ref().and_then(|v|v.get(i)).map(|v|v.value_mm)}
#[derive(Clone,Copy)]
struct ProbeStep{index:usize,h:f64,direction:f64}
impl ProbeStep{
    fn scheme(self)->&'static str{if self.direction==0.0{"symmetric"}else if self.direction>0.0{"positive_one_sided"}else{"negative_one_sided"}}
    fn rectangle_indices(self)->[usize;2]{if self.direction>0.0{[1,0]}else{[0,1]}}
    fn fine_rectangle_indices(self)->[usize;2]{if self.direction>0.0{[2,1]}else if self.direction<0.0{[1,2]}else{[2,3]}}
    fn offsets(self)->[f64;4]{
        let h=self.h;
        if self.direction==0.0{[-h,h,-h*0.5,h*0.5]}else{
            let d=self.direction*h;[d,d*0.5,d*0.25,d*0.75]
        }
    }
}
pub fn evaluate(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    if (s.steps.is_empty()&&s.model.variables.iter().any(|v|v.lower!=0.0||v.upper!=0.0))||s.steps.len()>32||s.interactions.len()>16||
        !s.slope_relative_tolerance.is_finite()||s.slope_relative_tolerance<0.0||
        !s.slope_absolute_tolerance.is_finite()||s.slope_absolute_tolerance<0.0{
        return Err("invalid sensitivity policy".into())
    }
    let n=s.model.variables.len();let mut steps=BTreeMap::new();
    for t in &s.steps{
        let i=s.model.variables.iter().position(|v|v.id==t.variable_id).ok_or("unknown sensitivity variable")?;
        let v=&s.model.variables[i];
        let h=t.step;
        if !h.is_finite()||h<=0.0||h*0.5==0.0{return Err("invalid sensitivity step".into())}
        // Do not choose a one-sided estimate simply to accommodate a
        // too-large step on an otherwise two-sided reviewed interval.
        let direction=if -h>=v.lower&&h<=v.upper{0.0}
            else if v.lower==0.0&&h<=v.upper{1.0}
            else if v.upper==0.0&&-h>=v.lower{-1.0}
            else{return Err("sensitivity step outside admissible domain; use a smaller symmetric step if both sides are available".into())};
        let step=ProbeStep{index:i,h,direction};
        let offsets=step.offsets();
        if offsets.iter().any(|x|!x.is_finite()||*x==0.0||*x<v.lower||*x>v.upper)||
            (0..4).any(|k|(0..k).any(|j|offsets[k]==offsets[j]))||
            steps.insert(t.variable_id.clone(),step).is_some(){
            return Err("duplicate or numerically indistinct sensitivity probes".into())
        }
    }
    let mut pairs=BTreeSet::new();
    for t in &s.interactions{
        if t.a==t.b||!steps.contains_key(&t.a)||!steps.contains_key(&t.b)||
            !pairs.insert(if t.a<t.b{(t.a.clone(),t.b.clone())}else{(t.b.clone(),t.a.clone())}){
            return Err("invalid interaction variable pair".into())
        }
    }
    let base_work=1usize+2*(4*s.steps.len()+4*s.interactions.len());
    // Preserve every original coarse probe. Spend any remaining shared
    // nonlinear work budget on complete half-scale rectangles in request order.
    let mut refined_interaction_count=0;
    while refined_interaction_count<s.interactions.len()&&
        propagation::within_work_budget(&s.model,base_work+8*(refined_interaction_count+1)){
        refined_interaction_count+=1;
    }
    let work=base_work+8*refined_interaction_count;
    let model=Model::new(exchange,&s.model,work)?;
    let baseline=model.solve("nominal".into(),vec![0.0;n],None,None)?;
    let nominal=baseline.measurements.as_ref().ok_or("sensitivity requires locally solved nominal assembly")?;
    let base_values:Vec<_>=nominal.iter().map(|v|v.value_mm).collect();
    let base_solution=baseline.solution.as_ref().ok_or("missing nominal solution")?;
    let seed=Some(base_solution.solver.parameters.as_slice());
    let (adj,graph)=graph(&s.model);
    let mut variables=Vec::new();
    // Each perturbation uses the same nominal continuation seed; never
    // chain unrelated +/- samples through each other.
    for t in &s.steps{
        let step=steps[&t.variable_id];let (i,h)=(step.index,step.h);let offsets=step.offsets();let mut cases=Vec::new();
        let mut direct_values=Vec::new();
        for (k,delta) in offsets.into_iter().enumerate(){
            let mut x=vec![0.0;n];x[i]=delta;
            direct_values.push(model.measurement_values(base_solution,&x,Some(&base_values)).ok());
            cases.push(model.solve(format!("sensitivity/{i}/{k}"),x,seed,Some(&base_values))?);
        }
        let window_changed=cases.iter().any(|r|changed(r,&baseline));
        let active_state_changed=cases.iter().any(|r|active_changed(r,&baseline,&s.model));
        let mut slopes=Vec::new();
        for (j,m) in s.model.measurements.iter().enumerate(){
            let close=|a:f64,b:f64|{
                let scale=a.abs().max(b.abs());
                if scale==0.0{return true}
                // Normalizing first avoids overflow of a-b and rel*scale.
                (a/scale-b/scale).abs()<=s.slope_relative_tolerance+s.slope_absolute_tolerance/scale
            };
            let (coarse,fine,negative,positive,fixed,consistent,one_consistent,inner,outer)=if step.direction==0.0{
                let coarse=slope(measurement(&cases[1],j),measurement(&cases[0],j),2.0*h);
                let fine=slope(measurement(&cases[3],j),measurement(&cases[2],j),h);
                let negative=slope(Some(base_values[j]),measurement(&cases[2],j),h*0.5);
                let positive=slope(measurement(&cases[3],j),Some(base_values[j]),h*0.5);
                let fixed=slope(direct(&direct_values[3],j),direct(&direct_values[2],j),h);
                let consistent=coarse.zip(fine).zip(negative.zip(positive)).map(|((a,b),(c,d))|
                    close(a,b)&&close(c,d)&&!window_changed&&!active_state_changed);
                (coarse,fine,negative,positive,fixed,consistent,None,None,None)
            }else{
                let base=Some(base_values[j]);
                let coarse=slope(measurement(&cases[0],j),base,offsets[0]);
                let fine=slope(measurement(&cases[1],j),base,offsets[1]);
                let inner=slope(measurement(&cases[2],j),base,offsets[2]);
                let outer=slope(measurement(&cases[0],j),measurement(&cases[3],j),offsets[0]-offsets[3]);
                let fixed=slope(direct(&direct_values[1],j),base,offsets[1]);
                let one_consistent=coarse.zip(fine).zip(inner.zip(outer)).map(|((a,b),(c,d))|
                    close(a,b)&&close(b,c)&&close(c,d)&&!window_changed&&!active_state_changed);
                let (negative,positive)=if step.direction<0.0{(fine,None)}else{(None,fine)};
                // Keep the two-sided consistency field absent: no
                // observations are available on the prohibited side.
                (coarse,fine,negative,positive,fixed,None,one_consistent,inner,outer)
            };
            slopes.push(Slope{measurement_id:m.id.clone(),nominal_mm:base_values[j],coarse_mm_per_unit:coarse,fine_mm_per_unit:fine,
                negative_side_mm_per_unit:negative,positive_side_mm_per_unit:positive,fixed_pose_mm_per_unit:fixed,
                reseating_component_mm_per_unit:fine.zip(fixed).map(|(a,b)|a-b).filter(|x|x.is_finite()),scale_and_side_consistent:consistent,
                one_sided_scale_consistent:one_consistent,inner_one_sided_mm_per_unit:inner,outer_one_sided_mm_per_unit:outer,
                contact_window_state_changed:window_changed,contact_active_state_changed:active_state_changed});
        }
        variables.push(VariableReport{variable_id:t.variable_id.clone(),unit:s.model.variables[i].unit.clone(),step:h,
            paths:paths(&adj,&s.model,&t.variable_id),slopes,cases,sampling_scheme:step.scheme(),signed_probe_offsets:offsets.to_vec()});
    }
    let mut interactions=Vec::new();
    for (interaction_index,t) in s.interactions.iter().enumerate(){
        let sa=steps[&t.a];let sb=steps[&t.b];let (i,k)=(sa.index,sb.index);
        let ai=sa.rectangle_indices();let bi=sb.rectangle_indices();
        let a=sa.offsets();let b=sb.offsets();
        let corner_offsets=[[a[ai[0]],b[bi[0]]],[a[ai[0]],b[bi[1]]],
            [a[ai[1]],b[bi[0]]],[a[ai[1]],b[bi[1]]]];
        let mut cases=Vec::new();
        for (j,[a,b]) in corner_offsets.into_iter().enumerate(){
            let mut x=vec![0.0;n];x[i]=a;x[k]=b;
            cases.push(model.solve(format!("interaction/{i}/{k}/{j}"),x,seed,Some(&base_values))?);
        }
        let afi=sa.fine_rectangle_indices();let bfi=sb.fine_rectangle_indices();
        let fine_offsets=[[a[afi[0]],b[bfi[0]]],[a[afi[0]],b[bfi[1]]],
            [a[afi[1]],b[bfi[0]]],[a[afi[1]],b[bfi[1]]]];
        let refine=interaction_index<refined_interaction_count;
        let mut fine_cases=Vec::new();
        if refine{
            for (j,[a,b]) in fine_offsets.into_iter().enumerate(){
                let mut x=vec![0.0;n];x[i]=a;x[k]=b;
                fine_cases.push(model.solve(format!("interaction/{i}/{k}/fine/{j}"),x,seed,Some(&base_values))?);
            }
        }
        let fine_window_changed=refine.then(||fine_cases.iter().any(|r|changed(r,&baseline)));
        let fine_active_changed=refine.then(||fine_cases.iter().any(|r|active_changed(r,&baseline,&s.model)));
        let av=variables.iter().find(|v|v.variable_id==t.a).ok_or("missing variable sensitivity")?;
        let bv=variables.iter().find(|v|v.variable_id==t.b).ok_or("missing variable sensitivity")?;
        // A mixed response is only locally interpretable within the same
        // observed branch as the nominal and all corresponding axis probes.
        let window_changed=cases.iter().chain(av.cases.iter()).chain(bv.cases.iter()).any(|r|changed(r,&baseline));
        let active_state_changed=cases.iter().chain(av.cases.iter()).chain(bv.cases.iter()).any(|r|active_changed(r,&baseline,&s.model));
        let mut slopes=Vec::new();
        for (j,m) in s.model.measurements.iter().enumerate(){
            let denominator=(a[ai[1]]-a[ai[0]])*(b[bi[1]]-b[bi[0]]);
            let mixed=(||{
                if !denominator.is_finite()||denominator==0.0{return None}
                let a=measurement(&cases[0],j)?;let b=measurement(&cases[1],j)?;
                let c=measurement(&cases[2],j)?;let d=measurement(&cases[3],j)?;
                let v=((d-c)-(b-a))/denominator;v.is_finite().then_some(v)
            })();
            let residuals:[Option<f64>;4]=std::array::from_fn(|k|{
                let a_index=ai[k/2];let b_index=bi[k%2];
                (||{
                    let v=(measurement(&cases[k],j)?-measurement(&av.cases[a_index],j)?)
                        -(measurement(&bv.cases[b_index],j)?-base_values[j]);
                    v.is_finite().then_some(v)
                })()
            });
            let resolved_corner_count=cases.iter().filter(|q|measurement(q,j).is_some_and(|v|v.is_finite())).count();
            let maximum=residuals.iter().flatten().map(|v|v.abs()).reduce(f64::max);
            let axes_consistent=av.slopes[j].qualified_local_slope().is_some()&&bv.slopes[j].qualified_local_slope().is_some();
            let stable_branch=!window_changed&&!active_state_changed;
            let stable=if stable_branch&&axes_consistent&&residuals.iter().all(Option::is_some){mixed}else{None};
            let status=if resolved_corner_count!=4||residuals.iter().any(Option::is_none){"incomplete_corner_or_axis_evidence"}
                else if !stable_branch{"contact_state_changed_observed_interaction_only"}
                else if !axes_consistent{"axis_inconsistent_observed_interaction_only"}
                else if stable.is_none(){"numeric_interaction_unavailable"}
                else{"single_scale_mixed_response_same_observed_branch"};
            let fine_mixed=if refine{(||{
                let denominator=(a[afi[1]]-a[afi[0]])*(b[bfi[1]]-b[bfi[0]]);
                if !denominator.is_finite()||denominator==0.0{return None}
                let a=measurement(&fine_cases[0],j)?;let b=measurement(&fine_cases[1],j)?;
                let c=measurement(&fine_cases[2],j)?;let d=measurement(&fine_cases[3],j)?;
                let v=((d-c)-(b-a))/denominator;v.is_finite().then_some(v)
            })()}else{None};
            let fine_residuals:Option<[Option<f64>;4]>=refine.then(||std::array::from_fn(|k|{
                (||{
                    let v=(measurement(&fine_cases[k],j)?-measurement(&av.cases[afi[k/2]],j)?)
                        -(measurement(&bv.cases[bfi[k%2]],j)?-base_values[j]);
                    v.is_finite().then_some(v)
                })()
            }));
            let same_branch=stable_branch&&fine_window_changed==Some(false)&&fine_active_changed==Some(false);
            // Relative tolerance is dimensionless. The existing absolute
            // slope tolerance has first-derivative units and is not reused.
            let two_scale_consistent=mixed.zip(fine_mixed).and_then(|(c,f)|{
                if !axes_consistent||!same_branch||residuals.iter().any(Option::is_none)||
                    !fine_residuals.as_ref().is_some_and(|v|v.iter().all(Option::is_some)){return None}
                let scale=c.abs().max(f.abs());
                Some(scale==0.0||(c/scale-f/scale).abs()<=s.slope_relative_tolerance)
            });
            let refinement_status=if !refine{"not_refined_work_budget"}else if !same_branch{"contact_state_changed_or_unresolved"}
                else if !axes_consistent{"axis_inconsistent"}else if two_scale_consistent==Some(true){"two_scale_relative_agreement"}
                else if two_scale_consistent==Some(false){"two_scale_relative_disagreement"}else{"incomplete_or_numeric_unavailable"};
            slopes.push(MixedSlope{measurement_id:m.id.clone(),mixed_mm_per_unit_product:mixed,
                positive_corner_additivity_residual_mm:if corner_offsets[3][0]>0.0&&corner_offsets[3][1]>0.0{residuals[3]}else{None},
                corner_additivity_residuals_mm:residuals,
                maximum_observed_abs_additivity_residual_mm:maximum,resolved_corner_count,
                stable_contact_branch:stable_branch,stable_mixed_mm_per_unit_product:stable,interaction_status:status,
                fine_mixed_mm_per_unit_product:fine_mixed,fine_corner_additivity_residuals_mm:fine_residuals,
                two_scale_consistent,two_scale_qualified_mixed_mm_per_unit_product:if two_scale_consistent==Some(true){fine_mixed}else{None},refinement_status});
        }
        interactions.push(InteractionReport{a:t.a.clone(),b:t.b.clone(),slopes,cases,corner_offsets,
            a_sampling_scheme:sa.scheme(),b_sampling_scheme:sb.scheme(),
            contact_window_state_changed:window_changed,contact_active_state_changed:active_state_changed,
            fine_corner_offsets:refine.then_some(fine_offsets),fine_cases,fine_contact_window_state_changed:fine_window_changed,fine_contact_active_state_changed:fine_active_changed});
    }
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Local symmetric two-scale or reviewed single-sided four-point perturbation solves from one nominal seed; fixed-pose versus reseated derivative and selected mixed finite differences over admissible signed rectangles with four observed additive residuals and nominal branch checks; optional half-scale rectangles within the shared work budget compare relative agreement, not a converged Hessian; contact graph paths are connectivity diagnostics, not a unique physical propagation path; unresolved evaluations omitted, no global sensitivity proof",
        graph,baseline,variables,interactions,refined_interaction_count,planned_solves_including_retry:work})
}
