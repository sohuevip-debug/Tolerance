//! Exact native witness measurement and nominal display geometry. Reused
//! by propagation so dimension annotations and the numerical measure agree.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet,VecDeque};
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,Sample,WorldPatch},trim_domain::CellClass};
use crate::{parametric_propagation::{MeasureKind,Measurement},parametric_constraints::{self,Witness},
    parametric_pose as solver,finite_position as pose,parametric_contact::{add,sub,dot,norm}};
type V=[f64;3];
#[derive(Clone,Debug,Serialize)]
pub struct Geometry{
    pub point_a_mm:V,pub point_b_mm:V,pub annotation_start_mm:V,pub annotation_end_mm:V,
    pub projection_direction_world:Option<V>,pub value_mm:f64,
}
fn finite(x:f64)->bool{x.is_finite()&&x.abs()<=1e12}
fn finite_vec(v:V)->bool{v.iter().copied().all(finite)}
fn interval(r:[f64;2])->bool{r.iter().copied().all(finite)&&r[0]<=r[1]}
pub(crate) fn evaluate(kind:&MeasureKind,a:Sample,b:Sample,ta:&pose::Pose,tb:&pose::Pose)->Result<Geometry,String>{
    let pa=pose::transform(a.point_mm,ta);let pb=pose::transform(b.point_mm,tb);
    let delta=sub(pb,pa);
    let (value,direction,end)=match kind{
        MeasureKind::SignedNormalGap=>{
            let n=pose::rotate(a.normal,ta.rotation_vector_rad);let v=dot(delta,n);
            (v,Some(n),add(pa,n.map(|x|x*v)))
        }
        MeasureKind::ProjectedDistance{direction_world,direction_follows_a}=>{
            if !finite_vec(*direction_world)||(norm(*direction_world)-1.0).abs()>1e-9{
                return Err("projection direction must be a reviewed unit vector".into())
            }
            let n=if *direction_follows_a{pose::rotate(*direction_world,ta.rotation_vector_rad)}else{*direction_world};
            let v=dot(delta,n);(v,Some(n),add(pa,n.map(|x|x*v)))
        }
        MeasureKind::PointDistance=>{
            let v=norm(delta);let n=if v>0.0{Some(delta.map(|x|x/v))}else{None};(v,n,pb)
        }
    };
    if !finite(value)||pa.iter().chain(&pb).chain(&end).any(|x|!x.is_finite())||
        direction.is_some_and(|n|!finite_vec(n)||(norm(n)-1.0).abs()>1e-8){
        return Err("functional measurement geometry overflow or invalid direction".into())
    }
    Ok(Geometry{point_a_mm:pa,point_b_mm:pb,annotation_start_mm:pa,annotation_end_mm:end,projection_direction_world:direction,value_mm:value})
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct TargetWitness{
    pub face:FaceKey,pub occt_tshape_id:u64,pub uv:[f64;2],
    pub native_trim_material_evidence:Option<String>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Target{
    pub id:String,pub a:TargetWitness,pub b:TargetWitness,pub kind:MeasureKind,
    pub limits_mm:Option<[f64;2]>,pub functional_source:Option<String>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub document_key:String,pub reviewer:Option<String>,pub targets:Vec<Target>,
    /// Optional existing reviewed contact graph, not automatically generated.
    pub reviewed_assembly:Option<solver::Scenario>,
    pub max_paths_per_target:usize,pub max_path_length:usize,pub max_graph_visits_per_target:usize,
}
#[derive(Debug,Serialize)]
pub struct ContactPath{
    pub occurrences:Vec<String>,pub contact_ids:Vec<String>,
}
#[derive(Debug,Serialize)]
pub struct PathSearch{
    pub paths:Vec<ContactPath>,pub visits:usize,pub incomplete:bool,pub basis:&'static str,
}
#[derive(Debug,Serialize)]
pub struct TargetReport{
    pub id:String,pub a:TargetWitness,pub b:TargetWitness,pub kind:MeasureKind,
    pub geometry:Geometry,pub geometric_error_sum_mm:f64,pub a_trim_classifier:&'static str,pub b_trim_classifier:&'static str,
    pub limits_mm:Option<[f64;2]>,pub nominal_within_limits:Option<bool>,pub functional_source:Option<String>,
    pub measurement:Option<Measurement>,pub path_search:Option<PathSearch>,pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub reviewer:Option<String>,pub targets:Vec<TargetReport>,pub basis:&'static str,
}
fn present(s:&str)->bool{!s.trim().is_empty()}
fn sample<'a>(patches:&'a[WorldPatch],w:&TargetWitness)->Result<(&'a WorldPatch,Sample,&'static str),String>{
    let p=patches.iter().find(|p|p.key==w.face&&p.occt_tshape_id==w.occt_tshape_id).ok_or("target native face identity mismatch")?;
    if w.uv.iter().any(|x|!x.is_finite()){return Err("invalid target UV".into())}
    let [u,v]=w.uv;
    let class=match p.patch.trim_domain.as_ref().map(|d|d.classify_cell([u,u],[v,v])){
        Some(CellClass::Outside)=>return Err("target UV classified outside trim".into()),
        Some(CellClass::Inside)=>"classified_inside",
        _=>"boundary_or_unverified",
    };
    let q=p.sample(u,v).map_err(|e|format!("invalid target sample: {e:?}"))?;
    Ok((p,q,class))
}
type Adj=BTreeMap<String,Vec<(String,String)>>;
fn graph(a:&solver::Scenario)->Adj{
    let mut adj:Adj=a.parts.iter().map(|p|(p.occurrence_key.clone(),vec![])).collect();
    for c in &a.mates{
        let x=&c.a.face.occurrence_key;let y=&c.b.face.occurrence_key;
        adj.entry(x.clone()).or_default().push((y.clone(),c.id.clone()));
        adj.entry(y.clone()).or_default().push((x.clone(),c.id.clone()));
    }
    for v in adj.values_mut(){v.sort();}
    adj
}
fn paths(adj:&Adj,a:&str,b:&str,r:&Request)->Result<PathSearch,String>{
    if !adj.contains_key(a)||!adj.contains_key(b){return Err("target occurrence outside reviewed assembly scope".into())}
    let mut queue=VecDeque::from([(vec![a.to_owned()],Vec::<String>::new())]);
    let mut out=Vec::new();let mut visits=0usize;let mut incomplete=false;
    while let Some((nodes,contacts))=queue.pop_front(){
        if visits>=r.max_graph_visits_per_target||out.len()>=r.max_paths_per_target{incomplete=true;break}
        visits+=1;let tail=nodes.last().ok_or("empty contact path")?;
        if tail==b{out.push(ContactPath{occurrences:nodes,contact_ids:contacts});continue}
        if contacts.len()>=r.max_path_length{
            if adj[tail].iter().any(|(next,_)|!nodes.contains(next)){incomplete=true;}continue
        }
        for (next,id) in &adj[tail]{
            if nodes.contains(next){continue}
            if queue.len()+visits>=r.max_graph_visits_per_target{incomplete=true;break}
            let mut n=nodes.clone();n.push(next.clone());let mut c=contacts.clone();c.push(id.clone());queue.push_back((n,c));
        }
    }
    Ok(PathSearch{paths:out,visits,incomplete,basis:"Reviewed contact graph simple paths, parallel contact IDs kept distinct; not a numerical additive dimension chain or physical load path."})
}
pub fn build(exchange:&Exchange,r:&Request)->Result<Report,String>{
    if r.document_key!=exchange.document_key||r.targets.is_empty()||r.targets.len()>64||
        !(1..=32).contains(&r.max_paths_per_target)||!(1..=32).contains(&r.max_path_length)||
        !(1..=10_000).contains(&r.max_graph_visits_per_target)||
        r.reviewer.as_deref().is_some_and(|s|!present(s)){return Err("invalid nominal target request".into())}
    let adj=if let Some(a)=&r.reviewed_assembly{solver::validate_scenario(exchange,a)?;Some(graph(a))}else{None};
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let identity=pose::Pose{pivot_mm:[0.0;3],translation_mm:[0.0;3],rotation_vector_rad:[0.0;3]};
    let mut ids=BTreeSet::new();let mut targets=Vec::new();
    for t in &r.targets{
        if !present(&t.id)||!ids.insert(&t.id)||(t.a.face==t.b.face&&t.a.uv==t.b.uv)||
            t.limits_mm.is_some_and(|x|!interval(x))||t.functional_source.as_deref().is_some_and(|x|!present(x)){
            return Err("invalid functional target metadata or limits".into())
        }
        let (pa,a,ca)=sample(&patches,&t.a)?;let (pb,b,cb)=sample(&patches,&t.b)?;
        let g=evaluate(&t.kind,a,b,&identity,&identity)?;
        let path_search=adj.as_ref().map(|adj|paths(adj,&t.a.face.occurrence_key,&t.b.face.occurrence_key,r)).transpose()?;
        let reviewed=if let (Some(_reviewer),Some(source),Some(limits),Some(ea),Some(eb))=
            (&r.reviewer,&t.functional_source,t.limits_mm,&t.a.native_trim_material_evidence,&t.b.native_trim_material_evidence){
            let a=Witness{face:t.a.face.clone(),occt_tshape_id:t.a.occt_tshape_id,uv:t.a.uv,evidence:ea.clone()};
            let b=Witness{face:t.b.face.clone(),occt_tshape_id:t.b.occt_tshape_id,uv:t.b.uv,evidence:eb.clone()};
            parametric_constraints::sample(&patches,&a)?;parametric_constraints::sample(&patches,&b)?;
            Some(Measurement{id:t.id.clone(),a,b,kind:t.kind.clone(),limits_mm:limits,
                source:format!("{} | reviewer: {}",source,r.reviewer.as_deref().unwrap_or(""))})
        }else{None};
        let status=if reviewed.is_some(){"reviewed_measurement_input_not_assembled_or_solved"}else{"nominal_display_candidate_missing_review_or_limits"};
        let error_sum=pa.geometric_error_mm+pb.geometric_error_mm;
        if !finite(error_sum){return Err("target geometry-error sum overflow".into())}
        targets.push(TargetReport{id:t.id.clone(),a:t.a.clone(),b:t.b.clone(),kind:t.kind.clone(),
            nominal_within_limits:t.limits_mm.map(|x|g.value_mm>=x[0]&&g.value_mm<=x[1]),geometry:g,
            geometric_error_sum_mm:error_sum,a_trim_classifier:ca,b_trim_classifier:cb,limits_mm:t.limits_mm,
            functional_source:t.functional_source.clone(),measurement:reviewed,path_search,status});
    }
    Ok(Report{document_key:exchange.document_key.clone(),reviewer:r.reviewer.clone(),targets,
        basis:"Nominal exact native UV samples and shared functional-measurement formulas. Projection annotation uses projected endpoint and separate actual witness; no inferred minimum clearance, limits, datum reference, solver pose or stack-up. Reviewed graph path is topological only."})
}

/// Exact expression equivalence, independent of nominal distance coincidence.
/// No approximate direction comparisons and no reversed signed-normal assumption.
pub(crate) fn same_witness(a:&Witness,b:&Witness)->bool{
    a.face==b.face&&a.occt_tshape_id==b.occt_tshape_id&&a.uv==b.uv
}
fn expression_sign(a:&Measurement,b:&Measurement)->Option<f64>{
    let direct=same_witness(&a.a,&b.a)&&same_witness(&a.b,&b.b);
    let reversed=same_witness(&a.a,&b.b)&&same_witness(&a.b,&b.a);
    if !direct&&!reversed{return None}
    match (&a.kind,&b.kind){
        (MeasureKind::PointDistance,MeasureKind::PointDistance)=>Some(1.0),
        (MeasureKind::SignedNormalGap,MeasureKind::SignedNormalGap) if direct=>Some(1.0),
        (MeasureKind::ProjectedDistance{direction_world:x,direction_follows_a:fa},
         MeasureKind::ProjectedDistance{direction_world:y,direction_follows_a:fb}) if fa==fb&&(direct||!*fa)=>{
            let dir=if x==y{1.0}else if *x==(*y).map(|v|-v){-1.0}else{return None};
            Some(if direct{dir}else{-dir})
        }
        _=>None,
    }
}
#[derive(Debug,Serialize)]
pub struct EquivalentLimitMember{
    pub measurement_id:String,pub sign_relative_to_reference:f64,pub limits_in_reference_mm:[f64;2],
}
#[derive(Debug,Serialize)]
pub struct EquivalentLimitGroup{
    pub reference_measurement_id:String,pub members:Vec<EquivalentLimitMember>,
    pub common_lower_mm:f64,pub common_upper_mm:f64,
    pub controlling_lower_ids:Vec<String>,pub controlling_upper_ids:Vec<String>,
    pub point_distance_requires_nonnegative:bool,pub lower_controlled_by_nonnegative_distance:bool,
    pub conflicting:bool,pub disjoint_by_mm:Option<f64>,
}
/// Call only on already-validated measurement definitions. A disjoint
/// intersection is a contradiction in the reviewed scalar limits themselves,
/// not an inference about distinct geometric contacts or unknown tolerances.
pub(crate) fn equivalent_limit_groups(measurements:&[Measurement])->Vec<EquivalentLimitGroup>{
    let mut used=vec![false;measurements.len()];let mut groups=Vec::new();
    for (i,a) in measurements.iter().enumerate(){
        if used[i]{continue}
        let mut members=Vec::new();
        for (j,b) in measurements.iter().enumerate().skip(i){
            if used[j]{continue}
            let Some(sign)=expression_sign(a,b)else{continue};
            used[j]=true;
            let bounds=if sign>0.0{b.limits_mm}else{[-b.limits_mm[1],-b.limits_mm[0]]};
            members.push(EquivalentLimitMember{measurement_id:b.id.clone(),sign_relative_to_reference:sign,limits_in_reference_mm:bounds});
        }
        let nonnegative=matches!(&a.kind,MeasureKind::PointDistance);
        let lower=members.iter().map(|m|m.limits_in_reference_mm[0]).fold(if nonnegative{0.0}else{f64::NEG_INFINITY},f64::max);
        let upper=members.iter().map(|m|m.limits_in_reference_mm[1]).fold(f64::INFINITY,f64::min);
        if members.is_empty(){continue}
        let conflicting=lower>upper;
        let controlling_lower_ids=members.iter().filter(|m|m.limits_in_reference_mm[0]==lower).map(|m|m.measurement_id.clone()).collect();
        let controlling_upper_ids=members.iter().filter(|m|m.limits_in_reference_mm[1]==upper).map(|m|m.measurement_id.clone()).collect();
        groups.push(EquivalentLimitGroup{reference_measurement_id:a.id.clone(),members,
            common_lower_mm:lower,common_upper_mm:upper,controlling_lower_ids,controlling_upper_ids,
            point_distance_requires_nonnegative:nonnegative,lower_controlled_by_nonnegative_distance:nonnegative&&lower==0.0,
            conflicting,disjoint_by_mm:conflicting.then_some(lower-upper)});
    }
    groups
}
