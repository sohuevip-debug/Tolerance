//! Conditional existence of a common adjustable configuration for each fixed
//! manufacturing vector. Reuses the existing compiled linear envelope and
//! interval solver. Does not equate witness existence with physical seating.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_core::bounded_envelope as be;
use tolerance_drafton_bridge::exchange::FaceKey;
use crate::{floating_envelope as floating,cylinder_field,profile_field,mobility};
#[derive(Clone,Copy,Debug,Deserialize,Serialize,PartialEq,Eq,PartialOrd,Ord)]
#[serde(rename_all="snake_case")]
pub enum TargetKind{Dimension,AxisZone,AxisGauge,PlanarSlab,CompositePattern,MultiPinGauge,CylindricalField,ProfileNodes,ProfileField}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Target{pub kind:TargetKind,pub id:String,pub evidence:String}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Case{pub id:String,pub values:Vec<f64>}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaseSet{
    pub reviewer:String,pub source:String,pub variable_order:Vec<String>,
    pub cases:Vec<Case>,pub targets:Vec<Target>,pub diagnose_unqualified_cases:bool,pub policy:be::Policy,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub scenario:floating::Scenario,pub qualification:CaseSet}
#[derive(Debug,Serialize)]
pub struct SelectedTarget{pub kind:TargetKind,pub id:String,pub evidence:String,pub faces:Vec<FaceKey>,pub acceptance:be::Acceptance,pub influence_factor_indices:Vec<usize>}
#[derive(Debug,Serialize)]
pub struct Search{
    pub visited_nodes:usize,pub retained_boxes:usize,pub discarded_infeasible_boxes:usize,pub boundary_excluded_boxes:usize,
    pub acceptance_excluded_boxes:usize,pub acceptance_unresolved_retained_boxes:usize,pub budget_exhausted:bool,
    pub first_witness:Option<Vec<f64>>,pub status:&'static str,
}
impl From<be::Report> for Search{
    fn from(r:be::Report)->Self{Self{visited_nodes:r.visited_nodes,retained_boxes:r.retained_boxes,discarded_infeasible_boxes:r.discarded_infeasible_boxes,
        boundary_excluded_boxes:r.boundary_excluded_boxes,acceptance_excluded_boxes:r.acceptance_excluded_boxes,
        acceptance_unresolved_retained_boxes:r.acceptance_unresolved_retained_boxes,budget_exhausted:r.budget_exhausted,first_witness:r.first_witness,status:r.status}}
}
#[derive(Debug,Serialize)]
pub struct Motion{pub id:String,pub translation_at_reference_mm:[f64;3],pub rotation_rad:[f64;3]}
#[derive(Debug,Serialize)]
pub struct PlanarMotion{pub id:String,pub translation_uv_mm:[f64;2],pub rotation_rad:f64}
#[derive(Debug,Serialize)]
pub struct Witness{
    pub normalized_vector:Vec<f64>,pub bodies:Vec<Motion>,pub datum_frames:Vec<Motion>,
    pub composite_patterns:Vec<PlanarMotion>,pub multi_pin_gauges:Vec<PlanarMotion>,
}
#[derive(Debug,Serialize)]
pub struct ProfileBound{
    pub id:String,pub face:FaceKey,pub original_limits_mm:be::Interval,pub sufficient_node_limits_mm:Option<be::Interval>,
    pub interpolation_remainder_mm:f64,pub geometry_error_mm:f64,
}
#[derive(Debug,Serialize)]
pub struct ManufacturingSlice{pub variable_id:String,pub interval:be::Interval}
#[derive(Debug,Serialize)]
pub struct CaseResult{
    pub id:String,pub values:Vec<f64>,#[serde(skip_serializing_if="Option::is_none")]pub manufacturing_slice:Option<ManufacturingSlice>,#[serde(skip_serializing_if="Vec::is_empty")]pub manufacturing_box:Vec<ManufacturingSlice>,#[serde(skip_serializing_if="Option::is_none")]pub fixed_adjustable_box_certificate:Option<be::BoxCertificate>,pub outside_variable_ids:Vec<String>,pub status:&'static str,
    pub selected_search:Option<Search>,pub necessary_profile_search:Option<Search>,pub selected_search_scope:&'static str,
    pub base_search:Option<Search>,pub witness:Option<Witness>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub reviewer:String,pub source:String,pub basis:&'static str,pub reference_origin_mm:[f64;3],pub reference_length_mm:f64,
    pub variable_order:Vec<String>,pub selected_targets:Vec<SelectedTarget>,pub acceptance:be::Acceptance,
    pub profile_bounds:Vec<ProfileBound>,pub influence:crate::floating_influence::Report,
    pub cases:Vec<CaseResult>,pub witnessed:usize,pub infeasible_in_model:usize,pub unresolved:usize,pub outside_domain:usize,
    pub finite_existence_bounds:[f64;2],
}
#[derive(Clone,Copy)]
pub(crate) struct Context<'a>{
    pub scenario:&'a floating::Scenario,pub system:&'a mobility::ConstraintSystem,
    pub domain:&'a [be::Interval],pub rows:&'a [be::Constraint],pub probes:&'a [be::Probe],pub zones:&'a [be::AxisZone],
    pub slabs:&'a [be::SlabZone],pub groups:&'a [be::AxisGroup],pub required:&'a [usize],
    pub frames:&'a [floating::DatumFrameTrace],pub patterns:&'a [floating::PatternTrace],pub pins:&'a [floating::MultiPinTrace],
    pub cylinder_fields:&'a [cylinder_field::Trace],pub profile_fields:&'a [profile_field::Trace],
}
fn unique(v:&mut Vec<usize>){v.sort_unstable();v.dedup()}
fn motion(id:&str,x:&[f64],i:usize,len:f64)->Motion{
    Motion{id:id.to_owned(),translation_at_reference_mm:[x[i]*len,x[i+1]*len,x[i+2]*len],rotation_rad:[x[i+3],x[i+4],x[i+5]]}
}
fn planar(id:&str,x:&[f64],i:[usize;3])->PlanarMotion{PlanarMotion{id:id.to_owned(),translation_uv_mm:[x[i[0]],x[i[1]]],rotation_rad:x[i[2]]}}
fn decode(c:&Context<'_>,x:&[f64])->Result<Witness,String>{
    if x.len()!=c.domain.len()||x.iter().any(|v|!v.is_finite()){return Err("invalid floating search witness vector".into())}
    let len=c.system.reference_length_mm;
    Ok(Witness{normalized_vector:x.to_vec(),bodies:c.system.free_occurrences.iter().enumerate().map(|(i,k)|motion(k,x,6*i,len)).collect(),
        datum_frames:c.frames.iter().map(|f|motion(&f.id,x,f.frame_columns[0],len)).collect(),
        composite_patterns:c.patterns.iter().map(|p|planar(&p.id,x,p.gauge_column_indices)).collect(),
        multi_pin_gauges:c.pins.iter().map(|p|planar(&p.id,x,p.gauge_column_indices)).collect()})
}
pub(crate) fn evaluate(c:&Context<'_>,r:&CaseSet)->Result<Report,String>{evaluate_inner(c,r,false,None)}
/// Empty target scope is allowed only for internal counterfactual diagnosis.
pub(crate) fn evaluate_subset(c:&Context<'_>,r:&CaseSet)->Result<Report,String>{evaluate_inner(c,r,true,None)}
/// Internal interval projection: exactly one manufacturing column is free
/// within each explicitly supplied range; all other offsets stay fixed.
pub(crate) fn evaluate_ranges(c:&Context<'_>,r:&CaseSet,variable:usize,ranges:&[be::Interval])->Result<Report,String>{
    let boxes:Vec<_>=ranges.iter().map(|&x|vec![x]).collect();
    evaluate_boxes(c,r,&[variable],&boxes)
}
/// Internal joint manufacturing boxes; all unspecified columns stay fixed.
pub(crate) fn evaluate_boxes(c:&Context<'_>,r:&CaseSet,variables:&[usize],boxes:&[Vec<be::Interval>])->Result<Report,String>{
    if !(1..=16).contains(&variables.len())||variables.iter().copied().collect::<BTreeSet<_>>().len()!=variables.len()||
        boxes.len()!=r.cases.len()||variables.iter().any(|&i|i>=c.scenario.variables.len()){
        return Err("invalid internal manufacturing box columns".into())
    }
    for row in boxes{
        if row.len()!=variables.len()||row.iter().zip(variables).any(|(x,&i)|{
            let v=&c.scenario.variables[i];!x.0.is_finite()||!x.1.is_finite()||x.0>x.1||x.0<v.lower||x.1>v.upper
        }){return Err("invalid internal manufacturing box bounds".into())}
    }
    evaluate_inner(c,r,false,Some((variables,boxes)))
}
fn evaluate_inner(c:&Context<'_>,r:&CaseSet,allow_empty:bool,ranges:Option<(&[usize],&[Vec<be::Interval>])>)->Result<Report,String>{
    let s=c.scenario;let d=c.system.free_occurrences.len()*6;
    let ids:Vec<_>=s.variables.iter().map(|v|v.id.clone()).collect();
    if r.reviewer.trim().is_empty()||r.source.trim().is_empty()||ids.is_empty()||ids!=r.variable_order||
        !(1..=32).contains(&r.cases.len())||r.targets.len()>64||(!allow_empty&&r.targets.is_empty()){
        return Err("invalid fixed manufacturing case set or variable order".into())
    }
    let mut selected=Vec::new();let mut seen=BTreeSet::new();let mut a=be::Acceptance::default();
    let mut profile_bounds=Vec::new();let mut sufficient_probes=c.probes.to_vec();let mut sufficient_empty=false;let mut profile_contracted=false;
    for t in &r.targets{
        if t.id.trim().is_empty()||t.evidence.trim().is_empty()||!seen.insert((t.kind,t.id.as_str())){return Err("duplicate or undocumented fixed-case target".into())}
        let prior=[a.probes.len(),a.axes.len(),a.slabs.len(),a.groups.len(),a.gauges.len()];
        let faces=match t.kind{
            TargetKind::Dimension=>{
                let i=s.measurements.iter().position(|v|v.id==t.id).ok_or("unknown dimension target")?;
                a.probes.push(i);vec![s.measurements[i].a.clone(),s.measurements[i].b.clone()]
            }
            TargetKind::AxisZone|TargetKind::AxisGauge=>{
                let i=s.axis_positions.iter().position(|v|v.id==t.id).ok_or("unknown axis target")?;
                if t.kind==TargetKind::AxisGauge{if c.zones[i].gauge.is_none(){return Err("selected axis has no reviewed gauge".into())}a.gauges.push(i)}
                else{a.axes.push(i)}
                vec![s.axis_positions[i].target.clone(),s.axis_positions[i].reference.clone()]
            }
            TargetKind::PlanarSlab=>{
                let i=s.planar_slabs.iter().position(|v|v.id==t.id).ok_or("unknown planar slab target")?;
                a.slabs.push(i);vec![s.planar_slabs[i].target.clone(),s.planar_slabs[i].reference.clone()]
            }
            TargetKind::CompositePattern=>{
                let p=c.patterns.iter().find(|v|v.id==t.id).ok_or("unknown composite pattern target")?;
                a.groups.push(p.group_index);p.upper_axis_indices.iter().flat_map(|&i|[s.axis_positions[i].target.clone(),s.axis_positions[i].reference.clone()]).collect()
            }
            TargetKind::MultiPinGauge=>{
                let p=c.pins.iter().find(|v|v.id==t.id).ok_or("unknown multi-pin gauge target")?;
                a.groups.push(p.group_index);p.original_axis_indices.iter().flat_map(|&i|[s.axis_positions[i].target.clone(),s.axis_positions[i].reference.clone()]).collect()
            }
            TargetKind::CylindricalField=>{
                let f=c.cylinder_fields.iter().find(|v|v.id==t.id).ok_or("unknown cylindrical field target")?;
                if f.roundness_slab_indices.is_empty()&&f.cylindricity_slab_index.is_none()&&f.straightness_axis_indices.is_empty(){return Err("cylindrical field has no modeled acceptance outputs".into())}
                a.slabs.extend_from_slice(&f.roundness_slab_indices);a.slabs.extend(f.cylindricity_slab_index);a.axes.extend_from_slice(&f.straightness_axis_indices);vec![f.face.clone()]
            }
            TargetKind::ProfileNodes|TargetKind::ProfileField=>{
                let f=c.profile_fields.iter().find(|v|v.id==t.id).ok_or("unknown profile target")?;
                if r.targets.iter().any(|v|v.id==t.id&&v.kind!=t.kind&&matches!(v.kind,TargetKind::ProfileNodes|TargetKind::ProfileField)){
                    return Err("select either profile nodes or the modeled whole field, not both".into())
                }
                a.probes.extend_from_slice(&f.probe_indices);
                if t.kind==TargetKind::ProfileField{
                    let inner=profile_field::conservative_node_limits(f)?;
                    profile_contracted|=f.interpolation_remainder_mm>0.0;
                    if let Some(v)=inner{for &i in &f.probe_indices{
                        sufficient_probes.get_mut(i).ok_or("missing selected profile probe")?.limits=v;
                    }}else{sufficient_empty=true;}
                    profile_bounds.push(ProfileBound{id:f.id.clone(),face:f.face.clone(),original_limits_mm:f.limits_mm,sufficient_node_limits_mm:inner,
                        interpolation_remainder_mm:f.interpolation_remainder_mm,geometry_error_mm:f.geometry_error_mm});
                }
                vec![f.face.clone()]
            }
        };
        let scope=be::Acceptance{probes:a.probes[prior[0]..].to_vec(),axes:a.axes[prior[1]..].to_vec(),slabs:a.slabs[prior[2]..].to_vec(),
            groups:a.groups[prior[3]..].to_vec(),gauges:a.gauges[prior[4]..].to_vec()};
        selected.push(SelectedTarget{kind:t.kind,id:t.id.clone(),evidence:t.evidence.clone(),faces,acceptance:scope,influence_factor_indices:Vec::new()});
    }
    unique(&mut a.probes);unique(&mut a.axes);unique(&mut a.slabs);unique(&mut a.groups);unique(&mut a.gauges);
    let pairs=c.slabs.iter().map(|q|q.differences.len()).sum::<usize>();
    let members=c.groups.iter().map(|q|q.axis_indices.len()).sum::<usize>();
    let per_node=c.rows.len().max(1).saturating_mul(r.policy.contraction_passes)
        .saturating_add(6*c.probes.len()+180*c.zones.len()+16*pairs+114*members+24*c.required.len()+24*a.gauges.len());
    let runs=r.cases.len().saturating_mul(1+(profile_contracted as usize)+(r.diagnose_unqualified_cases as usize));
    if r.policy.max_nodes==0||r.policy.max_nodes>8192||runs.saturating_mul(r.policy.max_nodes).saturating_mul(c.domain.len().max(1)).saturating_mul(per_node)>60_000_000{
        return Err("aggregate fixed-case interval work budget exceeded".into())
    }
    let mut case_ids=BTreeSet::new();
    for k in &r.cases{
        if k.id.trim().is_empty()||!case_ids.insert(k.id.as_str())||k.values.len()!=ids.len()||k.values.iter().any(|x|!x.is_finite()||x.abs()>1e12){
            return Err("invalid fixed manufacturing vector".into())
        }
    }
    let mut cases=Vec::new();let(mut witnessed,mut infeasible,mut unresolved,mut outside)=(0,0,0,0);
    for (case_index,k) in r.cases.iter().enumerate(){
        let manufacturing_slice=ranges.filter(|(cols,_)|cols.len()==1).map(|(cols,rs)|ManufacturingSlice{variable_id:ids[cols[0]].clone(),interval:rs[case_index][0]});
        let manufacturing_box:Vec<ManufacturingSlice>=if let Some((cols,rs))=ranges.filter(|(cols,_)|cols.len()>1){
            cols.iter().zip(&rs[case_index]).map(|(&i,&interval)|ManufacturingSlice{variable_id:ids[i].clone(),interval}).collect()
        }else{Vec::new()};
        let outside_ids:Vec<_>=k.values.iter().zip(&s.variables).filter(|(x,v)|**x<v.lower||**x>v.upper).map(|(_,v)|v.id.clone()).collect();
        if !outside_ids.is_empty(){
            outside+=1;cases.push(CaseResult{id:k.id.clone(),values:k.values.clone(),manufacturing_slice,manufacturing_box,fixed_adjustable_box_certificate:None,outside_variable_ids:outside_ids,status:"outside_reviewed_model_domain",selected_search:None,necessary_profile_search:None,selected_search_scope:"not_evaluated",base_search:None,witness:None});continue
        }
        let mut domain=c.domain.to_vec();
        for (i,&x) in k.values.iter().enumerate(){domain[d+i]=be::Interval(x,x)}
        if let Some((cols,rs))=ranges{for (&i,&interval) in cols.iter().zip(&rs[case_index]){domain[d+i]=interval;}}
        // The contracted field is sufficient, original node limits are
        // necessary. Only elimination under the necessary limits can prove
        // no whole-field configuration. Never decode a node-only witness as
        // a whole-field common configuration.
        let result=if sufficient_empty{None}else{Some(be::evaluate_with_acceptance(&domain,c.rows,&sufficient_probes,c.zones,c.slabs,c.groups,c.required,&a,r.policy)?)};
        let witness=result.as_ref().and_then(|r|r.first_witness.as_deref()).map(|x|decode(c,x)).transpose()?;
        // Freeze all adjustable body/datum/pattern/gauge columns at this
        // common numerical witness. Keep every manufacturing interval of
        // the original box untouched. Apply the sufficient profile limits.
        // A failed enclosure is inconclusive, not a robustness failure.
        let fixed_adjustable_box_certificate=if !manufacturing_box.is_empty(){
            if let Some(w)=&witness{
                let mut frozen=domain.clone();
                for (i,b) in frozen.iter_mut().enumerate(){
                    if i<d||i>=d+ids.len(){
                        let x=w.normalized_vector[i];
                        if x<b.0||x>b.1{return Err("adjustable witness outside original model bounds".into())}
                        *b=be::Interval(x,x);
                    }
                }
                Some(be::certify_uncontracted_box(&frozen,c.rows,&sufficient_probes,c.zones,c.slabs,c.groups,c.required,&a)?)
            }else{None}
        }else{None};
        let necessary=if witness.is_none()&&profile_contracted{
            Some(be::evaluate_with_acceptance(&domain,c.rows,c.probes,c.zones,c.slabs,c.groups,c.required,&a,r.policy)?)
        }else{None};
        let proven_empty=if profile_contracted{necessary.as_ref().is_some_and(|v|v.retained_boxes==0)}
            else{result.as_ref().is_some_and(|v|v.retained_boxes==0)};
        let status=if witness.is_some(){witnessed+=1;"common_configuration_witness_in_linear_model"}
            else if proven_empty{infeasible+=1;"no_common_configuration_in_linear_model"}
            else{unresolved+=1;"common_configuration_unresolved"};
        let base_search=if witness.is_none()&&r.diagnose_unqualified_cases{
            Some(Search::from(be::evaluate_with_boundaries(&domain,c.rows,c.probes,c.zones,c.slabs,c.groups,c.required,r.policy)?))
        }else{None};
        let scope=if sufficient_empty{"sufficient_profile_interval_empty"}else if profile_contracted{"sufficient_contracted_profile_limits"}else{"selected_exact_model_limits"};
        cases.push(CaseResult{id:k.id.clone(),values:k.values.clone(),manufacturing_slice,manufacturing_box,fixed_adjustable_box_certificate,outside_variable_ids:Vec::new(),status,selected_search:result.map(Search::from),
            necessary_profile_search:necessary.map(Search::from),selected_search_scope:scope,base_search,witness});
    }
    let n=cases.len() as f64;
    let influence=crate::floating_influence::build(c,&a);
    for t in &mut selected{
        t.influence_factor_indices=crate::floating_influence::selected_factor_indices(c,&t.acceptance,&influence);
    }
    Ok(Report{reviewer:r.reviewer.clone(),source:r.source.clone(),basis:"Existence of a common configuration for explicitly selected constraints and fixed manufacturing offsets in the reviewed numerical first-order model. Adjustable body, datum, pattern and gauge columns remain shared within each case. A witness is not a physical seated pose; no universal quantifier over unlisted manufacturing states. ProfileNodes selects sampled nodes only. ProfileField requires confirmed interpolation; inward-contracted node limits give sufficient modeled whole-field feasibility, and original node limits give necessary infeasibility evidence. A gap between these searches is unknown. Nominal geometry error is reported separately, not certified or absorbed into the model. Outside-domain and unresolved cases widen finite existence bounds; no probability or standard compliance.",
        reference_origin_mm:c.system.reference_origin_mm,reference_length_mm:c.system.reference_length_mm,variable_order:ids,selected_targets:selected,acceptance:a,profile_bounds,influence,cases,
        witnessed,infeasible_in_model:infeasible,unresolved,outside_domain:outside,finite_existence_bounds:[witnessed as f64/n,(witnessed+unresolved+outside) as f64/n]})
}
