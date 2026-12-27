//! Structural multi-loop and multi-target analysis of a reviewed scenario.
//! Contact graph cycles are not additive scalar chains, DOF rank or sensitivity.
//! No new geometry, inferred manufacturing tolerances or solve.
use serde::Serialize;
use std::collections::{BTreeMap,BTreeSet,VecDeque};
use tolerance_drafton_bridge::exchange::{Exchange,FaceKey};
use crate::{parametric_pose as pose,parametric_propagation::{Scenario,Model}};
#[derive(Debug,Serialize)]
pub struct Step{pub contact_id:String,pub from_occurrence:String,pub to_occurrence:String,pub reversed:bool}
#[derive(Debug,Serialize)]
pub struct Loop{pub closing_contact_id:String,pub component:usize,pub oriented_steps:Vec<Step>}
#[derive(Debug,Serialize)]
pub struct Component{
    pub index:usize,pub occurrences:Vec<String>,pub contact_ids:Vec<String>,
    pub spanning_tree_contact_ids:Vec<String>,pub cycle_rank:usize,
    pub fixed_occurrences:Vec<String>,pub nominal_fixed_occurrences:Vec<String>,
    pub nonzero_fixed_occurrences:Vec<String>,pub bounded_free_pose_coordinate_count:usize,
}
#[derive(Debug,Serialize)]
pub struct VariableLink{
    pub variable_id:String,pub directly_bound_measurement_faces:Vec<FaceKey>,
    pub contact_bound_faces:Vec<FaceKey>,pub reachable_components:Vec<usize>,
}
#[derive(Debug,Serialize)]
pub struct ReferencePath{
    pub endpoint:FaceKey,pub fixed_occurrence:String,pub contact_path:Vec<Step>,
    pub equally_near_fixed_occurrences:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct Target{
    pub measurement_id:String,pub a:FaceKey,pub b:FaceKey,pub components:Vec<usize>,
    pub shortest_contact_path:Option<Vec<Step>>,pub reachable_loop_ids:Vec<String>,
    pub links:Vec<VariableLink>,
    pub endpoint_reference_paths:Vec<ReferencePath>,pub distinct_contact_components:bool,
    pub potential_nonfixed_variable_ids:Vec<String>,pub endpoints_without_direct_bindings:Vec<FaceKey>,
}
#[derive(Debug,Serialize)]
pub struct FaceInventory{
    pub face:FaceKey,pub occt_tshape_id:u64,pub contact_ids:Vec<String>,
    pub measurement_ids:Vec<String>,pub bound_variable_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct Coupling{
    pub a_measurement_id:String,pub b_measurement_id:String,
    pub shared_candidate_variable_ids:Vec<String>,pub common_contact_components:Vec<usize>,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,pub components:Vec<Component>,
    pub loops:Vec<Loop>,pub targets:Vec<Target>,pub target_couplings:Vec<Coupling>,
    pub face_inventory:Vec<FaceInventory>,pub unbound_reviewed_face_count:usize,
    pub total_contact_cycle_rank:usize,
    pub equivalent_measurement_limit_groups:Vec<crate::parametric_measurement::EquivalentLimitGroup>,
    pub exact_scalar_limit_conflict_count:usize,
    pub fixed_contact_gap_groups:Vec<FixedContactGapGroup>,pub fixed_contact_target_checks:Vec<FixedContactTargetCheck>,
    pub sliding_contacts_excluded_from_scalar_checks:usize,
    pub nonfixed_variables_without_structural_target_link:Vec<String>,
    pub cross_component_target_ids:Vec<String>,
    pub multiply_bound_effect_channels:Vec<EffectChannel>,pub equivalent_variable_actions:Vec<EquivalentVariableAction>,
}
#[derive(Debug,Serialize)]
pub struct FixedContactGapGroup{
    pub reference_contact_id:String,pub contact_ids:Vec<String>,
    pub ideal_gap_intersection_mm:[f64;2],pub residual_relaxed_gap_intersection_mm:[f64;2],
    pub ideal_conflict:bool,pub residual_relaxed_conflict:bool,
}
#[derive(Debug,Serialize)]
pub struct FixedContactTargetCheck{
    pub measurement_id:String,pub contact_ids:Vec<String>,pub target_limits_mm:[f64;2],
    pub necessary_ideal_range_mm:Option<[f64;2]>,pub necessary_residual_relaxed_range_mm:Option<[f64;2]>,
    pub ideal_disjoint:bool,pub residual_relaxed_disjoint:bool,
}
use crate::parametric_measurement::same_witness as witness_equal;
fn fixed(m:&pose::Mate)->bool{m.a_sliding.is_none()&&m.b_sliding.is_none()}
fn gap_range(m:&pose::Mate,residual:f64)->[f64;2]{
    use crate::parametric_constraints::ContactKind;
    let distance=m.max_pair_distance_mm+residual;
    let [lo,hi]=match &m.kind{
        ContactKind::Bilateral{allowed_gap_mm:[lo,hi]}=>[*lo-residual,*hi+residual],
        ContactKind::Unilateral{minimum_gap_mm:lo}=>[*lo-residual,distance],
    };
    [lo.max(-distance),hi.min(distance)]
}
fn intersect(a:[f64;2],b:[f64;2])->[f64;2]{[a[0].max(b[0]),a[1].min(b[1])]}
fn empty(a:[f64;2])->bool{a[0]>a[1]}
pub(crate) fn fixed_contact_checks(assembly:&pose::Scenario,measurements:&[crate::parametric_propagation::Measurement])->(Vec<FixedContactGapGroup>,Vec<FixedContactTargetCheck>){
    use crate::parametric_propagation::MeasureKind;
    let mates=&assembly.mates;let residual=assembly.residual_mm;
    let mut used=vec![false;mates.len()];let mut groups=Vec::new();let mut checks=Vec::new();
    for (i,a) in mates.iter().enumerate(){
        if used[i]||!fixed(a){continue}
        let mut ids=Vec::new();let mut ideal=gap_range(a,0.0);let mut relaxed=gap_range(a,residual);
        let mut ideal_distance=a.max_pair_distance_mm;let mut relaxed_distance=ideal_distance+residual;
        for (j,b) in mates.iter().enumerate().skip(i){
            if used[j]||!fixed(b)||!witness_equal(&a.a,&b.a)||!witness_equal(&a.b,&b.b){continue}
            used[j]=true;ids.push(b.id.clone());
            ideal=intersect(ideal,gap_range(b,0.0));relaxed=intersect(relaxed,gap_range(b,residual));
            ideal_distance=ideal_distance.min(b.max_pair_distance_mm);
            relaxed_distance=relaxed_distance.min(b.max_pair_distance_mm+residual);
        }
        for m in measurements{
            let direct=witness_equal(&a.a,&m.a)&&witness_equal(&a.b,&m.b);
            let reverse=witness_equal(&a.a,&m.b)&&witness_equal(&a.b,&m.a);
            let distance_range=|gap:[f64;2],max:f64|{
                // An already empty gap interval has no possible distance.
                if empty(gap){return None}
                let minimum=if gap[0]>0.0{gap[0]}else if gap[1]<0.0{-gap[1]}else{0.0};
                Some([minimum,max])
            };
            let (x,y)=match &m.kind{
                MeasureKind::SignedNormalGap if direct=>(Some(ideal),Some(relaxed)),
                MeasureKind::PointDistance if direct||reverse=>(distance_range(ideal,ideal_distance),distance_range(relaxed,relaxed_distance)),
                _=>continue,
            };
            checks.push(FixedContactTargetCheck{measurement_id:m.id.clone(),contact_ids:ids.clone(),target_limits_mm:m.limits_mm,
                necessary_ideal_range_mm:x,necessary_residual_relaxed_range_mm:y,ideal_disjoint:x.is_none_or(|x|empty(intersect(x,m.limits_mm))),
                residual_relaxed_disjoint:y.is_none_or(|y|empty(intersect(y,m.limits_mm)))});
        }
        groups.push(FixedContactGapGroup{reference_contact_id:a.id.clone(),contact_ids:ids,
            ideal_gap_intersection_mm:ideal,residual_relaxed_gap_intersection_mm:relaxed,
            ideal_conflict:empty(ideal),residual_relaxed_conflict:empty(relaxed)});
    }
    (groups,checks)
}
#[derive(Debug,Serialize)]
pub struct EffectChannel{
    pub face:FaceKey,pub occt_tshape_id:u64,pub effect_kind:&'static str,
    pub variable_ids:Vec<String>,pub nonfixed_variable_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct EquivalentVariableAction{
    pub a_variable_id:String,pub b_variable_id:String,pub a_unit:String,pub b_unit:String,
    pub a_bounds:[f64;2],pub b_bounds:[f64;2],pub sign_relative_to_a:f64,
    pub affected_faces:Vec<FaceKey>,pub both_nonfixed:bool,
}
use crate::parametric_propagation::{Binding,Effect};
fn effect_kind(e:&Effect)->&'static str{match e{
    Effect::Translation{..}=>"translation",Effect::PrimaryRadius{..}=>"primary_radius",
    Effect::TorusMinorRadius{..}=>"torus_minor_radius",Effect::FeatureTilt{..}=>"feature_tilt",
    Effect::UvForm{..}=>"uv_form",
}}
fn coefficient_sign<const N:usize>(a:&[f64;N],b:&[f64;N])->Option<f64>{
    if a==b{Some(1.0)}else if *a==(*b).map(|x|-x){Some(-1.0)}else{None}
}
fn effect_sign(a:&Effect,b:&Effect)->Option<f64>{
    match (a,b){
        (Effect::Translation{mm_per_unit:a},Effect::Translation{mm_per_unit:b})=>coefficient_sign(a,b),
        (Effect::PrimaryRadius{mm_per_unit:a},Effect::PrimaryRadius{mm_per_unit:b})|
        (Effect::TorusMinorRadius{mm_per_unit:a},Effect::TorusMinorRadius{mm_per_unit:b})=>coefficient_sign(&[*a],&[*b]),
        (Effect::FeatureTilt{pivot_mm:p,rotation_rad_per_unit:a},Effect::FeatureTilt{pivot_mm:q,rotation_rad_per_unit:b}) if p==q=>coefficient_sign(a,b),
        (Effect::UvForm{direction_world:d,coefficients_mm_per_unit:a},Effect::UvForm{direction_world:e,coefficients_mm_per_unit:b})=>
            Some(coefficient_sign(d,e)?*coefficient_sign(a,b)?),
        _=>None,
    }
}
fn binding_audit(s:&Scenario)->(Vec<EffectChannel>,Vec<EquivalentVariableAction>){
    let mut channels=BTreeMap::<(FaceKey,u64,&'static str),Vec<String>>::new();
    let mut by_variable=BTreeMap::<&str,Vec<&Binding>>::new();
    for b in &s.bindings{
        channels.entry((b.face.clone(),b.occt_tshape_id,effect_kind(&b.effect))).or_default().push(b.variable_id.clone());
        by_variable.entry(b.variable_id.as_str()).or_default().push(b);
    }
    let nonfixed=|id:&str|s.variables.iter().any(|v|v.id==id&&[v.lower,v.upper]!=[0.0,0.0]);
    let multiple=channels.into_iter().filter_map(|((face,id,kind),mut ids)|{
        ids.sort();ids.dedup();if ids.len()<2{return None}
        let nonfixed_variable_ids=ids.iter().filter(|v|nonfixed(v)).cloned().collect();
        Some(EffectChannel{face,occt_tshape_id:id,effect_kind:kind,variable_ids:ids,nonfixed_variable_ids})
    }).collect();
    let mut aliases=Vec::new();
    for (i,a) in s.variables.iter().enumerate(){for b in s.variables.iter().skip(i+1){
        let x=&by_variable[a.id.as_str()];let y=&by_variable[b.id.as_str()];
        if x.len()!=y.len()||x.is_empty(){continue}
        let mut sign=None;let mut consistent=true;
        for u in x{
            // Validation guarantees at most one binding per variable,
            // exact face and effect kind, so no ambiguous matching.
            let v=y.iter().find(|v|v.face==u.face&&v.occt_tshape_id==u.occt_tshape_id&&effect_kind(&v.effect)==effect_kind(&u.effect));
            let Some(q)=v.and_then(|v|effect_sign(&u.effect,&v.effect))else{consistent=false;break};
            if sign.is_some_and(|previous|previous!=q){consistent=false;break}
            sign=Some(q);
        }
        if consistent{if let Some(sign)=sign{
            aliases.push(EquivalentVariableAction{a_variable_id:a.id.clone(),b_variable_id:b.id.clone(),a_unit:a.unit.clone(),b_unit:b.unit.clone(),
                a_bounds:[a.lower,a.upper],b_bounds:[b.lower,b.upper],sign_relative_to_a:sign,
                affected_faces:x.iter().map(|q|q.face.clone()).collect::<BTreeSet<_>>().into_iter().collect(),
                both_nonfixed:nonfixed(&a.id)&&nonfixed(&b.id)});
        }}
    }}
    (multiple,aliases)
}
type Adj=Vec<Vec<(usize,usize)>>;
fn path(adj:&Adj,start:usize,end:usize)->Option<Vec<(usize,usize,usize)>>{
    if start==end{return Some(vec![])}
    let mut parent=vec![None;adj.len()];
    let mut seen=vec![false;adj.len()];seen[start]=true;
    let mut q=VecDeque::from([start]);
    while let Some(a)=q.pop_front(){
        for &(b,e) in &adj[a]{
            if seen[b]{continue}seen[b]=true;parent[b]=Some((a,e));q.push_back(b);
        }
        if seen[end]{break}
    }
    if !seen[end]{return None}
    let mut out=Vec::new();let mut at=end;
    while at!=start{let (from,e)=parent[at]?;out.push((from,at,e));at=from;}
    out.reverse();Some(out)
}
fn step(s:&Scenario,a:usize,b:usize,e:usize)->Step{
    let from=&s.assembly.parts[a].occurrence_key;let to=&s.assembly.parts[b].occurrence_key;
    let mate=&s.assembly.mates[e];
    Step{contact_id:mate.id.clone(),from_occurrence:from.clone(),to_occurrence:to.clone(),
        reversed:&mate.a.face.occurrence_key!=from}
}
pub fn analyze(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    pose::validate_scenario(exchange,&s.assembly)?;
    Model::new(exchange,s,1)?;
    let n=s.assembly.parts.len();
    let index:BTreeMap<_,_>=s.assembly.parts.iter().enumerate().map(|(i,p)|(p.occurrence_key.as_str(),i)).collect();
    let mut adj:Adj=vec![vec![];n];let mut tree:Adj=vec![vec![];n];
    let mut edges=Vec::new();
    for (e,m) in s.assembly.mates.iter().enumerate(){
        let a=*index.get(m.a.face.occurrence_key.as_str()).ok_or("unknown contact occurrence A")?;
        let b=*index.get(m.b.face.occurrence_key.as_str()).ok_or("unknown contact occurrence B")?;
        edges.push((a,b));adj[a].push((b,e));adj[b].push((a,e));
    }
    for list in &mut adj{list.sort_by(|a,b|s.assembly.mates[a.1].id.cmp(&s.assembly.mates[b.1].id));}
    let mut roots:Vec<_>=(0..n).collect();roots.sort_by_key(|&i|s.assembly.parts[i].occurrence_key.as_str());
    let mut assignment=vec![usize::MAX;n];let mut components=Vec::new();let mut used=BTreeSet::new();
    for root in roots{
        if assignment[root]!=usize::MAX{continue}
        let c=components.len();assignment[root]=c;
        let mut q=VecDeque::from([root]);let mut members=vec![];let mut contact_edges=BTreeSet::new();let mut tree_edges=vec![];
        while let Some(a)=q.pop_front(){
            members.push(s.assembly.parts[a].occurrence_key.clone());
            for &(b,e) in &adj[a]{
                contact_edges.insert(e);
                if assignment[b]!=usize::MAX{continue}
                assignment[b]=c;used.insert(e);tree_edges.push(s.assembly.mates[e].id.clone());
                tree[a].push((b,e));tree[b].push((a,e));q.push_back(b);
            }
        }
        members.sort();tree_edges.sort();
        let mut contact_ids:Vec<_>=contact_edges.iter().map(|&e|s.assembly.mates[e].id.clone()).collect();contact_ids.sort();
        let cycle_rank=contact_edges.len()+1-members.len();
        let mut fixed_occurrences=Vec::new();let mut nominal_fixed_occurrences=Vec::new();
        let mut nonzero_fixed_occurrences=Vec::new();let mut bounded_free_pose_coordinate_count=0;
        for key in &members{
            let part=&s.assembly.parts[index[key.as_str()]];
            let free=(0..3).filter(|&k|part.translation_bounds_mm[0][k]!=part.translation_bounds_mm[1][k]).count()
                +(0..3).filter(|&k|part.rotation_bounds_rad[0][k]!=part.rotation_bounds_rad[1][k]).count();
            bounded_free_pose_coordinate_count+=free;
            if free==0{
                fixed_occurrences.push(key.clone());
                if part.translation_bounds_mm==[[0.0;3];2]&&part.rotation_bounds_rad==[[0.0;3];2]{
                    nominal_fixed_occurrences.push(key.clone());
                }else{nonzero_fixed_occurrences.push(key.clone());}
            }
        }
        components.push(Component{index:c,occurrences:members,contact_ids,spanning_tree_contact_ids:tree_edges,cycle_rank,
            fixed_occurrences,nominal_fixed_occurrences,nonzero_fixed_occurrences,bounded_free_pose_coordinate_count});
    }
    let mut loops=Vec::new();
    for (e,&(a,b)) in edges.iter().enumerate(){
        if used.contains(&e){continue}
        let mut steps=vec![step(s,a,b,e)];
        let reverse=path(&tree,b,a).ok_or("missing spanning tree path")?;
        steps.extend(reverse.into_iter().map(|(a,b,e)|step(s,a,b,e)));
        loops.push(Loop{closing_contact_id:s.assembly.mates[e].id.clone(),component:assignment[a],oriented_steps:steps});
    }
    loops.sort_by(|a,b|a.closing_contact_id.cmp(&b.closing_contact_id));
    let mut faces=BTreeMap::<FaceKey,FaceInventory>::new();
    for (w,id,contact) in s.assembly.mates.iter().flat_map(|m|[(&m.a,&m.id,true),(&m.b,&m.id,true)])
        .chain(s.measurements.iter().flat_map(|m|[(&m.a,&m.id,false),(&m.b,&m.id,false)])){
        let row=faces.entry(w.face.clone()).or_insert_with(||FaceInventory{face:w.face.clone(),occt_tshape_id:w.occt_tshape_id,
            contact_ids:vec![],measurement_ids:vec![],bound_variable_ids:vec![]});
        if row.occt_tshape_id!=w.occt_tshape_id{return Err("inconsistent face identity".into())}
        if contact{row.contact_ids.push(id.clone())}else{row.measurement_ids.push(id.clone())}
    }
    for bind in &s.bindings{
        let f=faces.get_mut(&bind.face).ok_or("binding outside reviewed witness inventory")?;
        if f.occt_tshape_id!=bind.occt_tshape_id{return Err("binding native identity mismatch".into())}
        f.bound_variable_ids.push(bind.variable_id.clone());
    }
    for f in faces.values_mut(){
        f.contact_ids.sort();f.contact_ids.dedup();f.measurement_ids.sort();f.measurement_ids.dedup();
        f.bound_variable_ids.sort();f.bound_variable_ids.dedup();
    }
    let mut targets=Vec::new();
    for m in &s.measurements{
        let a=index[m.a.face.occurrence_key.as_str()];let b=index[m.b.face.occurrence_key.as_str()];
        let scope=BTreeSet::from([assignment[a],assignment[b]]);
        let mut links=Vec::new();
        for v in &s.variables{
            let mut direct=BTreeSet::new();let mut contact=BTreeSet::new();let mut reachable=BTreeSet::new();
            for bind in s.bindings.iter().filter(|b|b.variable_id==v.id){
                let c=assignment[index[bind.face.occurrence_key.as_str()]];
                if bind.face==m.a.face||bind.face==m.b.face{direct.insert(bind.face.clone());reachable.insert(c);}
                if scope.contains(&c)&&!faces[&bind.face].contact_ids.is_empty(){
                    contact.insert(bind.face.clone());reachable.insert(c);
                }
            }
            if !direct.is_empty()||!contact.is_empty(){
                links.push(VariableLink{variable_id:v.id.clone(),directly_bound_measurement_faces:direct.into_iter().collect(),
                    contact_bound_faces:contact.into_iter().collect(),reachable_components:reachable.into_iter().collect()});
            }
        }
        let mut endpoint_reference_paths=Vec::new();
        for (face,start) in [(&m.a.face,a),(&m.b.face,b)]{
            let mut candidates:Vec<_>=components[assignment[start]].fixed_occurrences.iter().filter_map(|k|
                path(&adj,start,index[k.as_str()]).map(|p|(k,p))).collect();
            candidates.sort_by(|a,b|a.1.len().cmp(&b.1.len()).then(a.0.cmp(b.0)));
            if let Some((key,p))=candidates.first(){
                let equally_near_fixed_occurrences=candidates.iter().filter(|(_,q)|q.len()==p.len()).map(|(k,_)|k.to_string()).collect();
                endpoint_reference_paths.push(ReferencePath{endpoint:face.clone(),fixed_occurrence:key.to_string(),
                    contact_path:p.iter().map(|&(a,b,e)|step(s,a,b,e)).collect(),equally_near_fixed_occurrences});
            }
        }
        let potential_nonfixed_variable_ids=s.variables.iter().filter(|v|[v.lower,v.upper]!=[0.0,0.0]&&
            links.iter().any(|q|q.variable_id==v.id)).map(|v|v.id.clone()).collect();
        let endpoints_without_direct_bindings=[&m.a.face,&m.b.face].into_iter()
            .filter(|f|faces[*f].bound_variable_ids.is_empty()).cloned().collect::<BTreeSet<_>>().into_iter().collect();
        targets.push(Target{measurement_id:m.id.clone(),a:m.a.face.clone(),b:m.b.face.clone(),components:scope.iter().copied().collect(),
            shortest_contact_path:path(&adj,a,b).map(|p|p.into_iter().map(|(a,b,e)|step(s,a,b,e)).collect()),
            reachable_loop_ids:loops.iter().filter(|l|scope.contains(&l.component)).map(|l|l.closing_contact_id.clone()).collect(),links,endpoint_reference_paths,
            distinct_contact_components:assignment[a]!=assignment[b],potential_nonfixed_variable_ids,endpoints_without_direct_bindings});
    }
    let mut target_couplings=Vec::new();
    for i in 0..targets.len(){for j in i+1..targets.len(){
        let a=&targets[i];let b=&targets[j];
        let shared:Vec<_>=a.links.iter().filter(|x|b.links.iter().any(|y|x.variable_id==y.variable_id)).map(|x|x.variable_id.clone()).collect();
        let common:Vec<_>=a.components.iter().copied().filter(|c|b.components.contains(c)).collect();
        if !shared.is_empty()||!common.is_empty(){target_couplings.push(Coupling{a_measurement_id:a.measurement_id.clone(),
            b_measurement_id:b.measurement_id.clone(),shared_candidate_variable_ids:shared,common_contact_components:common});}
    }}
    let total_contact_cycle_rank=components.iter().map(|c|c.cycle_rank).sum();
    let unbound_reviewed_face_count=faces.values().filter(|f|f.bound_variable_ids.is_empty()).count();
    let equivalent_measurement_limit_groups=crate::parametric_measurement::equivalent_limit_groups(&s.measurements);
    let exact_scalar_limit_conflict_count=equivalent_measurement_limit_groups.iter().filter(|g|g.conflicting).count();
    let (fixed_contact_gap_groups,fixed_contact_target_checks)=fixed_contact_checks(&s.assembly,&s.measurements);
    let sliding_contacts_excluded_from_scalar_checks=s.assembly.mates.iter().filter(|m|!fixed(m)).count();
    let nonfixed_variables_without_structural_target_link=s.variables.iter().filter(|v|[v.lower,v.upper]!=[0.0,0.0]&&
        !targets.iter().any(|t|t.links.iter().any(|l|l.variable_id==v.id))).map(|v|v.id.clone()).collect();
    let cross_component_target_ids=targets.iter().filter(|t|t.distinct_contact_components).map(|t|t.measurement_id.clone()).collect();
    let (multiply_bound_effect_channels,equivalent_variable_actions)=binding_audit(s);
    Ok(Report{document_key:exchange.document_key.clone(),basis:"Reviewed structural contact multigraph and exact face binding inventory. Fundamental loops include parallel contacts; reachability only over-approximates possible reseating influence, not numerical sensitivity, covariance or independent scalar stackups. Unbound faces do not imply missing tolerance. Exact equivalent measurement interval contradictions concern identical scalar expressions, not unrelated contact or assembly feasibility. Fixed ordered contact witnesses provide necessary gap and distance intervals including the solver residual allowance; these arithmetic diagnostics do not certify full nonlinear infeasibility. Sliding and reversed normal expressions are excluded. Fixed-reference paths, unlinked variables and free bound-coordinate counts are structural diagnostics, not datum-frame qualification, physical mobility rank or grounds to discard variables. Equivalent variable actions compare complete exact effect inventories and report same/opposite coefficient signs, not physical identity, process correlation or duplicate tolerance proof.",components,loops,targets,target_couplings,face_inventory:faces.into_values().collect(),unbound_reviewed_face_count,total_contact_cycle_rank,equivalent_measurement_limit_groups,exact_scalar_limit_conflict_count,fixed_contact_gap_groups,fixed_contact_target_checks,sliding_contacts_excluded_from_scalar_checks,nonfixed_variables_without_structural_target_link,cross_component_target_ids,multiply_bound_effect_channels,equivalent_variable_actions})
}
