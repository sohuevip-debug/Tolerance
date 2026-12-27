//! Deterministic manufacturing-case continuation on one reviewed parametric
//! assembly. Shared variable bindings perturb local feature witnesses before
//! the same multi-body finite contact solve. Not a worst-case or yield proof.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::sdt::Variable;
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,WorldPatch,Sample,Surface}};
use crate::{parametric_pose as solver,parametric_constraints::{self,Witness},parametric_contact::{add,sub,norm,dot},finite_position as pose};
type V=[f64;3];
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Effect{
    /// Constant displacement in nominal world frame, applied before body pose.
    Translation{mm_per_unit:V},
    /// Reference radius on cone/sphere, major radius on ring torus.
    PrimaryRadius{mm_per_unit:f64},
    TorusMinorRadius{mm_per_unit:f64},
    /// A shared feature orientation error about a reviewed nominal-world pivot.
    FeatureTilt{pivot_mm:V,rotation_rad_per_unit:V},
    /// Directional displacement field on normalized UV: [1,u,v,u²,uv,v²].
    UvForm{direction_world:V,coefficients_mm_per_unit:[f64;6]},
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Binding{pub variable_id:String,pub face:FaceKey,pub occt_tshape_id:u64,pub source:String,pub effect:Effect}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum MeasureKind{
    SignedNormalGap,
    ProjectedDistance{direction_world:V,direction_follows_a:bool},
    PointDistance,
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Measurement{
    pub id:String,pub a:Witness,pub b:Witness,pub kind:MeasureKind,
    pub limits_mm:[f64;2],pub source:String,
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Case{pub id:String,pub values:Vec<f64>}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub assembly:solver::Scenario,pub variables:Vec<Variable>,pub bindings:Vec<Binding>,
    pub measurements:Vec<Measurement>,#[serde(default)]pub cases:Vec<Case>,
    /// Use previous locally satisfied result as initial state; cold retry on
    /// an unresolved continuation. Results can be path dependent.
    #[serde(default)]pub continuation:bool,
}
#[derive(Clone,Debug,Serialize)]
pub struct Value{pub id:String,pub value_mm:f64,pub deviation_from_baseline_mm:Option<f64>,pub within_limits:bool}
#[derive(Debug,Serialize)]
pub struct MeasurementGeometry{
    pub id:String,pub a:Witness,pub b:Witness,pub limits_mm:[f64;2],
    pub geometry:crate::parametric_measurement::Geometry,
}
#[derive(Debug,Serialize)]
pub struct CaseReport{
    pub id:String,pub values:Vec<f64>,pub warm_started:bool,pub cold_retried:bool,
    pub solution:Option<solver::Report>,pub measurements:Option<Vec<Value>>,pub status:&'static str,pub diagnostic:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct MeasurementSummary{
    pub id:String,pub baseline_mm:Option<f64>,pub observed_range_mm:Option<[f64;2]>,pub observed_deviation_range_mm:Option<[f64;2]>,
    pub controlling_min_case:Option<String>,pub controlling_max_case:Option<String>,pub observed_out_of_limits:usize,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub model:&'static str,pub variable_order:Vec<String>,pub bindings:Vec<Binding>,
    pub nominal:CaseReport,pub cases:Vec<CaseReport>,pub summaries:Vec<MeasurementSummary>,
    pub satisfied_cases:usize,pub unresolved_cases:usize,pub all_observed_within_limits:Option<bool>,
}
fn finite(x:f64)->bool{x.is_finite()&&x.abs()<=1e12}
fn interval(r:[f64;2])->bool{r.iter().copied().all(finite)&&r[0]<=r[1]}
pub(crate) fn within_work_budget(s:&Scenario,planned_solves:usize)->bool{
    planned_solves.saturating_mul(s.assembly.max_iterations).saturating_mul(205).saturating_mul(s.assembly.mates.len())<=30_000_000
}
pub(crate) struct Model<'a>{exchange:&'a Exchange,s:&'a Scenario,patches:Vec<WorldPatch>,binding_indices:BTreeMap<FaceKey,Vec<(usize,usize)>>}
impl<'a> Model<'a>{
    pub(crate) fn new(exchange:&'a Exchange,s:&'a Scenario,planned_solves:usize)->Result<Self,String>{
        if exchange.document_key!=s.assembly.document_key||s.variables.is_empty()||s.variables.len()>48||s.bindings.is_empty()||s.bindings.len()>512||
            s.measurements.is_empty()||s.measurements.len()>32||s.cases.len()>128||planned_solves==0{return Err("invalid propagation dimensions".into())}
        let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
        let parts:BTreeSet<_>=s.assembly.parts.iter().map(|p|p.occurrence_key.as_str()).collect();
        let mut eligible=BTreeSet::new();let mut measurement_ids=BTreeSet::new();
        for m in &s.assembly.mates{eligible.insert(m.a.face.clone());eligible.insert(m.b.face.clone());}
        for m in &s.measurements{
            if m.id.trim().is_empty()||!measurement_ids.insert(&m.id)||m.source.trim().is_empty()||!interval(m.limits_mm)||
                (m.a.face==m.b.face&&m.a.uv==m.b.uv)||
                !parts.contains(m.a.face.occurrence_key.as_str())||!parts.contains(m.b.face.occurrence_key.as_str()){
                return Err("invalid functional witness".into())
            }
            if let MeasureKind::ProjectedDistance{direction_world:d,..}=&m.kind{
                if !d.iter().copied().all(finite)||(norm(*d)-1.0).abs()>1e-9{return Err("measurement direction must be unit".into())}
            }
            for w in [&m.a,&m.b]{parametric_constraints::sample(&patches,w)?;eligible.insert(w.face.clone());}
        }
        let mut ids=BTreeMap::new();
        for (i,v) in s.variables.iter().enumerate(){
            if v.id.trim().is_empty()||v.unit.trim().is_empty()||v.source.trim().is_empty()||
                !interval([v.lower,v.upper])||v.lower>0.0||v.upper<0.0||ids.insert(v.id.as_str(),i).is_some(){
                return Err("variable requires valid evidence and signed interval containing nominal zero".into())
            }
        }
        let mut binding_indices=BTreeMap::<FaceKey,Vec<(usize,usize)>>::new();let mut used=BTreeSet::new();let mut unique=BTreeSet::new();
        let mut tilt_pivots=BTreeMap::<FaceKey,V>::new();
        for (binding_index,b) in s.bindings.iter().enumerate(){
            let i=*ids.get(b.variable_id.as_str()).ok_or("unknown manufacturing variable")?;
            if b.source.trim().is_empty()||!eligible.contains(&b.face)||
                !patches.iter().any(|p|p.key==b.face&&p.occt_tshape_id==b.occt_tshape_id){return Err("unbound or unreviewed manufacturing face".into())}
            let amp=s.variables[i].lower.abs().max(s.variables[i].upper.abs());
            let patch=patches.iter().find(|p|p.key==b.face).ok_or("missing manufacturing patch")?;
            let tag=match &b.effect{
                Effect::Translation{mm_per_unit:v}=>{
                    if !v.iter().copied().all(finite)||norm(*v)==0.0||norm(*v)*amp>1e6{return Err("invalid translation effect".into())}
                    0
                }
                Effect::PrimaryRadius{mm_per_unit:v}=>{
                    if !finite(*v)||*v==0.0||v.abs()*amp>1e6||matches!(&patch.patch.surface,Surface::Nurbs{..}){
                        return Err("primary radius requires reviewed analytic support".into())
                    }
                    1
                }
                Effect::TorusMinorRadius{mm_per_unit:v}=>{
                    if !finite(*v)||*v==0.0||v.abs()*amp>1e6||!matches!(&patch.patch.surface,Surface::Torus{..}){
                        return Err("minor radius requires ring torus".into())
                    }
                    2
                }
                Effect::FeatureTilt{pivot_mm,rotation_rad_per_unit:v}=>{
                    if !pivot_mm.iter().chain(v.iter()).copied().all(finite)||norm(*v)==0.0||norm(*v)*amp>1.0||
                        tilt_pivots.insert(b.face.clone(),*pivot_mm).is_some_and(|x|x!=*pivot_mm){
                        return Err("invalid feature tilt or incompatible pivot".into())
                    }
                    3
                }
                Effect::UvForm{direction_world:d,coefficients_mm_per_unit:c}=>{
                    let a=c.iter().map(|x|x.abs()).sum::<f64>();
                    if !d.iter().chain(c.iter()).copied().all(finite)||(norm(*d)-1.0).abs()>1e-9||
                        a==0.0||a*amp>1e6{return Err("invalid UV form mode".into())}
                    4
                }
            };
            if !unique.insert((i,b.face.clone(),tag)){return Err("duplicate manufacturing effect".into())}
            binding_indices.entry(b.face.clone()).or_default().push((binding_index,i));used.insert(i);
        }
        if used.len()!=s.variables.len(){return Err("unused manufacturing variable".into())}
        let mut case_ids=BTreeSet::new();
        for c in &s.cases{
            if c.id.trim().is_empty()||c.id=="nominal"||!case_ids.insert(&c.id)||c.values.len()!=s.variables.len()||
                c.values.iter().zip(&s.variables).any(|(x,v)|!finite(*x)||*x<v.lower||*x>v.upper){return Err("invalid manufacturing case".into())}
        }
        // Bound total worst-case nonlinear residual work, including retry.
        if !within_work_budget(s,planned_solves){return Err("propagation nonlinear work budget exceeded".into())}
        Ok(Self{exchange,s,patches,binding_indices})
    }
    fn validate_offsets(&self,x:&[f64])->Result<(),String>{
        if x.len()!=self.s.variables.len()||x.iter().zip(&self.s.variables).any(|(q,v)|!finite(*q)||*q<v.lower||*q>v.upper){
            return Err("offset vector outside reviewed signed variable domain or order length".into())
        }
        Ok(())
    }
    fn vary(&self,p:&WorldPatch,uv:[f64;2],q:Sample,x:&[f64])->Result<Sample,String>{
        let mut shift=[0.0;3];let mut tilt=[0.0;3];let mut pivot=None;
        let mut primary=0.0;let mut minor=0.0;
        let mut form=[0.0;3];let mut form_du=[0.0;3];let mut form_dv=[0.0;3];
        let su=p.patch.u[1]-p.patch.u[0];let sv=p.patch.v[1]-p.patch.v[0];
        let u=(uv[0]-p.patch.u[0])/su;let v=(uv[1]-p.patch.v[0])/sv;
        // Preserve original binding order within each face while avoiding a
        // scan of unrelated faces at every native witness evaluation.
        for &(binding_index,i) in self.binding_indices.get(&p.key).into_iter().flatten(){
            let b=&self.s.bindings[binding_index];let a=x[i];
            match &b.effect{
                Effect::Translation{mm_per_unit:v}=>shift=add(shift,v.map(|v|v*a)),
                Effect::PrimaryRadius{mm_per_unit:v}=>primary+=v*a,
                Effect::TorusMinorRadius{mm_per_unit:v}=>minor+=v*a,
                Effect::FeatureTilt{pivot_mm,rotation_rad_per_unit:v}=>{
                    pivot=Some(*pivot_mm);tilt=add(tilt,v.map(|v|v*a));
                }
                Effect::UvForm{direction_world:d,coefficients_mm_per_unit:c}=>{
                    let f=(c[0]+c[1]*u+c[2]*v+c[3]*u*u+c[4]*u*v+c[5]*v*v)*a;
                    let fu=(c[1]+2.0*c[3]*u+c[4]*v)*a/su;
                    let fv=(c[2]+c[4]*u+2.0*c[5]*v)*a/sv;
                    form=add(form,d.map(|x|x*f));form_du=add(form_du,d.map(|x|x*fu));form_dv=add(form_dv,d.map(|x|x*fv));
                }
            }
        }
        // All effects are combined at one native UV point in deterministic
        // order: analytic size, directional form field, feature tilt, offset.
        let resized=if primary!=0.0||minor!=0.0{Some(p.resized(primary,minor).map_err(|e|format!("nonphysical size variation: {e:?}"))?)}else{None};
        let active=resized.as_ref().unwrap_or(p);
        let mut sample=if resized.is_some(){active.sample(uv[0],uv[1]).map_err(|e|format!("invalid resized surface: {e:?}"))?}else{q};
        if form!=[0.0;3]||form_du!=[0.0;3]||form_dv!=[0.0;3]{
            let d=active.differential(uv[0],uv[1]).map_err(|e|format!("invalid form differential: {e:?}"))?;
            let unit=|x:V|->Result<V,String>{let l=norm(x);if !l.is_finite()||l<1e-14{return Err("singular feature differential".into())}Ok(x.map(|v|v/l))};
            let base=unit(crate::mobility::cross(unit(d.du_mm)?,unit(d.dv_mm)?))?;
            let raw=unit(crate::mobility::cross(unit(add(d.du_mm,form_du))?,unit(add(d.dv_mm,form_dv))?))?;
            let sign=if dot(base,d.sample.normal)>=0.0{1.0}else{-1.0};
            let normal=raw.map(|x|x*sign);
            if dot(normal,d.sample.normal)<=0.0{return Err("local form field reverses or folds the nominal normal".into())}
            sample=Sample{point_mm:add(d.sample.point_mm,form),normal};
        }
        if let Some(pivot_mm)=pivot{
            let feature=pose::Pose{pivot_mm,translation_mm:[0.0;3],rotation_vector_rad:tilt};
            pose::validate(&feature)?;
            sample.point_mm=pose::transform(sample.point_mm,&feature);
            sample.normal=pose::rotate(sample.normal,tilt);
        }
        sample.point_mm=add(sample.point_mm,shift);
        if !sample.point_mm.iter().chain(sample.normal.iter()).copied().all(finite)||
            (norm(sample.normal)-1.0).abs()>1e-8{return Err("feature perturbation overflow or invalid normal".into())}
        Ok(sample)
    }
    pub(crate) fn measurement_geometry(&self,r:&solver::Report,x:&[f64])->Result<Vec<MeasurementGeometry>,String>{
        self.validate_offsets(x)?;
        if r.document_key!=self.exchange.document_key{return Err("measurement pose revision mismatch".into())}
        let poses:BTreeMap<_,_>=r.parts.iter().map(|p|(p.occurrence_key.as_str(),&p.pose)).collect();
        if poses.len()!=r.parts.len()||poses.len()!=self.s.assembly.parts.len()||self.s.assembly.parts.iter().any(|p|!poses.contains_key(p.occurrence_key.as_str())){
            return Err("measurement pose occurrence inventory mismatch".into())
        }
        let mut out=Vec::new();
        for m in &self.s.measurements{
            let (pa,a)=parametric_constraints::sample(&self.patches,&m.a)?;
            let (pb,b)=parametric_constraints::sample(&self.patches,&m.b)?;
            let a=self.vary(pa,m.a.uv,a,x)?;let b=self.vary(pb,m.b.uv,b,x)?;
            let ta=*poses.get(m.a.face.occurrence_key.as_str()).ok_or("missing measurement pose A")?;
            let tb=*poses.get(m.b.face.occurrence_key.as_str()).ok_or("missing measurement pose B")?;
            let geometry=crate::parametric_measurement::evaluate(&m.kind,a,b,ta,tb)?;
            out.push(MeasurementGeometry{id:m.id.clone(),a:m.a.clone(),b:m.b.clone(),limits_mm:m.limits_mm,geometry});
        }
        Ok(out)
    }
    pub(crate) fn measurement_values(&self,r:&solver::Report,x:&[f64],baseline:Option<&[f64]>)->Result<Vec<Value>,String>{
        if baseline.is_some_and(|b|b.len()!=self.s.measurements.len()||b.iter().any(|v|!finite(*v))){return Err("invalid ordered baseline measurements".into())}
        let mut out=Vec::new();
        for (i,m) in self.measurement_geometry(r,x)?.into_iter().enumerate(){
            let value=m.geometry.value_mm;
            let deviation_from_baseline_mm=if let Some(b)=baseline{Some(value-*b.get(i).ok_or("missing baseline measurement")?)}else{None};
            out.push(Value{id:m.id,value_mm:value,deviation_from_baseline_mm,within_limits:value>=m.limits_mm[0]&&value<=m.limits_mm[1]});
        }
        Ok(out)
    }
    pub(crate) fn solve(&self,id:String,x:Vec<f64>,warm:Option<&[f64]>,baseline:Option<&[f64]>)->Result<CaseReport,String>{
        self.validate_offsets(&x)?;
        let vary=|p:&WorldPatch,uv:[f64;2],q:Sample|self.vary(p,uv,q,&x);
        let mut solved=solver::evaluate_variant(self.exchange,&self.s.assembly,&vary,warm);
        let retry=warm.is_some()&&solved.as_ref().map_or(true,|r|!r.locally_satisfied);
        if retry{solved=solver::evaluate_variant(self.exchange,&self.s.assembly,&vary,None)}
        let r=match solved{
            Ok(r)=>r,
            Err(e) if id!="nominal"=>return Ok(CaseReport{id,values:x,warm_started:warm.is_some(),cold_retried:retry,
                solution:None,measurements:None,status:"case_evaluation_error_not_infeasible",diagnostic:Some(e)}),
            Err(e)=>return Err(e),
        };
        let (measurements,diagnostic)=if r.locally_satisfied{
            match self.measurement_values(&r,&x,baseline){
                Ok(v)=>(Some(v),None),
                Err(e) if id!="nominal"=>(None,Some(e)),
                Err(e)=>return Err(e),
            }
        }else{(None,None)};
        let status=if measurements.is_some(){"local_solution_observed"}else if diagnostic.is_some(){"measurement_error_not_infeasible"}else{"unresolved_local_search_not_infeasible"};
        Ok(CaseReport{id,values:x,warm_started:warm.is_some(),cold_retried:retry,solution:Some(r),measurements,status,diagnostic})
    }
}
pub fn evaluate(exchange:&Exchange,s:&Scenario)->Result<Report,String>{
    if s.cases.is_empty(){return Err("explicit manufacturing cases required".into())}
    let planned=1usize.saturating_add(s.cases.len().saturating_mul(if s.continuation{2}else{1}));
    let model=Model::new(exchange,s,planned)?;
    let nominal=model.solve("nominal".into(),vec![0.0;s.variables.len()],None,None)?;
    let baseline=nominal.measurements.as_ref().map(|m|m.iter().map(|v|v.value_mm).collect::<Vec<_>>());
    let mut seed=nominal.solution.as_ref().filter(|r|r.locally_satisfied).map(|r|r.solver.parameters.clone());
    let mut reports=Vec::new();
    for c in &s.cases{
        let warm=if s.continuation{seed.as_deref()}else{None};
        let r=model.solve(c.id.clone(),c.values.clone(),warm,baseline.as_deref())?;
        if let Some(sol)=r.solution.as_ref().filter(|r|r.locally_satisfied){seed=Some(sol.solver.parameters.clone())}
        reports.push(r);
    }
    let mut summaries=Vec::new();
    for (i,m) in s.measurements.iter().enumerate(){
        let mut low:Option<(f64,String)>=None;let mut high:Option<(f64,String)>=None;let mut violations=0;
        for r in &reports{if let Some(values)=&r.measurements{
            let v=&values[i];if !v.within_limits{violations+=1}
            if low.as_ref().is_none_or(|q|v.value_mm<q.0){low=Some((v.value_mm,r.id.clone()))}
            if high.as_ref().is_none_or(|q|v.value_mm>q.0){high=Some((v.value_mm,r.id.clone()))}
        }}
        let range=low.as_ref().zip(high.as_ref()).map(|(l,h)|[l.0,h.0]);
        let base=baseline.as_ref().map(|v|v[i]);
        summaries.push(MeasurementSummary{id:m.id.clone(),baseline_mm:base,observed_range_mm:range,
            observed_deviation_range_mm:range.zip(base).map(|(r,b)|r.map(|x|x-b)),
            controlling_min_case:low.map(|x|x.1),controlling_max_case:high.map(|x|x.1),observed_out_of_limits:violations});
    }
    let satisfied=reports.iter().filter(|r|r.measurements.is_some()).count();let unresolved=reports.len()-satisfied;
    let observed_pass=if summaries.iter().any(|m|m.observed_out_of_limits>0){Some(false)}else if unresolved==0{Some(true)}else{None};
    Ok(Report{document_key:exchange.document_key.clone(),model:"Explicit deterministic shared variable cases; finite local pose and sliding re-solve; observed functional measurements only; continuation may select different local solutions; not worst-case enclosure, probability or solid interference",
        variable_order:s.variables.iter().map(|v|v.id.clone()).collect(),bindings:s.bindings.clone(),nominal,cases:reports,summaries,
        satisfied_cases:satisfied,unresolved_cases:unresolved,all_observed_within_limits:observed_pass})
}
