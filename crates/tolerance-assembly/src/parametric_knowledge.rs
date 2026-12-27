//! Explicit standard/company tolerance and process capability knowledge for
//! reviewed parametric B-Rep. Nothing is a recovered PMI requirement.
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,Surface,WorldPatch}};
use crate::catalog::Context;
#[derive(Clone,Copy,Debug,Deserialize,Serialize,PartialEq,Eq,PartialOrd,Ord)]
#[serde(rename_all="snake_case")]
pub enum Kind{ConeSectionDiameter,ConeSemiAngle,SphereDiameter,TorusMajorDiameter,TorusMinorDiameter,SurfaceProfileWidth}
impl Kind{
    fn units(self)->&'static str{if self==Self::ConeSemiAngle{"rad"}else{"mm"}}
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Source{
    pub document:String,pub edition:String,pub clause_or_table:String,pub evidence:String,
}
fn present(s:&str)->bool{!s.trim().is_empty()}
fn finite(x:f64)->bool{x.is_finite()&&x.abs()<=1e12}
impl Source{
    fn valid(&self)->bool{[&self.document,&self.edition,&self.clause_or_table,&self.evidence].iter().all(|s|present(s))}
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Applicability{
    pub kind:Kind,pub process:String,pub material:String,pub grade:String,
    /// Lookup interval (min,max], in characteristic units.
    pub min_nominal:f64,pub max_nominal:f64,
}
impl Applicability{
    fn valid(&self)->bool{[&self.process,&self.material,&self.grade].iter().all(|s|present(s))&&
        finite(self.min_nominal)&&finite(self.max_nominal)&&self.min_nominal>=0.0&&self.max_nominal>self.min_nominal}
    fn group(&self)->(Kind,&str,&str,&str){(self.kind,&self.process,&self.material,&self.grade)}
    fn matches(&self,kind:Kind,ctx:&crate::catalog::OccurrenceContext,nominal:f64)->bool{
        self.kind==kind&&self.process==ctx.process&&self.material==ctx.material&&self.grade==ctx.grade&&
        nominal>self.min_nominal&&nominal<=self.max_nominal
    }
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Specification{
    /// Algebraic deviations relative to the characteristic magnitude.
    SignedDeviation{lower:f64,upper:f64},
    /// Total profile zone width; no implied centering or datum system.
    ProfileZoneWidth{width_mm:f64},
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct StandardRule{pub id:String,pub applicability:Applicability,pub source:Source,pub specification:Specification}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct ProcessRule{
    pub id:String,pub applicability:Applicability,pub source:Source,
    /// Empirical descriptive values for the SAME scalar characteristic, not
    /// independent normal-distribution parameters or guaranteed process bounds.
    pub sample_count:usize,pub mean_signed_offset:f64,pub sample_sigma:f64,
    pub observed_signed_offset_range:[f64;2],pub cost_per_feature:Option<f64>,pub cost_unit:Option<String>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Catalog{
    pub id:String,pub revision:String,pub standard_rules:Vec<StandardRule>,pub process_rules:Vec<ProcessRule>,
}
fn check_ranges<'a>(items:impl Iterator<Item=&'a Applicability>)->Result<(),String>{
    let mut groups:BTreeMap<_,Vec<&Applicability>>=BTreeMap::new();
    for a in items{groups.entry(a.group()).or_default().push(a);}
    for g in groups.values_mut(){
        g.sort_by(|a,b|a.min_nominal.total_cmp(&b.min_nominal));
        if g.windows(2).any(|w|w[0].max_nominal>w[1].min_nominal){return Err("ambiguous overlapping parametric knowledge ranges".into())}
    }Ok(())
}
fn validate(c:&Catalog)->Result<(),String>{
    if !present(&c.id)||!present(&c.revision)||(c.standard_rules.is_empty()&&c.process_rules.is_empty())||
        c.standard_rules.len()>10_000||c.process_rules.len()>10_000{return Err("invalid parametric knowledge catalog".into())}
    let mut ids=BTreeSet::new();
    for r in &c.standard_rules{
        if !present(&r.id)||!ids.insert(&r.id)||!r.applicability.valid()||!r.source.valid(){return Err("invalid standard rule metadata".into())}
        match &r.specification{
            Specification::SignedDeviation{lower,upper} if r.applicability.kind!=Kind::SurfaceProfileWidth&&finite(*lower)&&finite(*upper)&&lower<=upper=>{},
            Specification::ProfileZoneWidth{width_mm} if r.applicability.kind==Kind::SurfaceProfileWidth&&finite(*width_mm)&&*width_mm>0.0=>{},
            _=>return Err("standard rule characteristic and specification mismatch".into())
        }
    }
    for r in &c.process_rules{
        let [lo,hi]=r.observed_signed_offset_range;
        if !present(&r.id)||!ids.insert(&r.id)||!r.applicability.valid()||!r.source.valid()||
            r.applicability.kind==Kind::SurfaceProfileWidth||!(2..=100_000_000).contains(&r.sample_count)||
            !finite(r.mean_signed_offset)||!finite(r.sample_sigma)||r.sample_sigma<0.0||!finite(lo)||!finite(hi)||lo>hi||
            r.mean_signed_offset<lo||r.mean_signed_offset>hi||
            r.cost_per_feature.is_some()!=r.cost_unit.is_some()||
            r.cost_per_feature.is_some_and(|x|!finite(x)||x<0.0)||r.cost_unit.as_deref().is_some_and(|s|!present(s)){
            return Err("invalid scalar process knowledge rule".into())
        }
    }
    check_ranges(c.standard_rules.iter().map(|r|&r.applicability))?;
    check_ranges(c.process_rules.iter().map(|r|&r.applicability))
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum Characteristic{
    ConeSectionDiameter{v:f64,section_evidence:String},
    ConeSemiAngle,SphereDiameter,TorusMajorDiameter,TorusMinorDiameter,
    /// Reference size must be supplied by engineer; profile has no nominal
    /// width equal to the B-Rep recovery tolerance.
    SurfaceProfileWidth{reference_size_mm:f64,selection_evidence:String},
}
impl Characteristic{
    fn kind(&self)->Kind{match self{Self::ConeSectionDiameter{..}=>Kind::ConeSectionDiameter,Self::ConeSemiAngle=>Kind::ConeSemiAngle,
        Self::SphereDiameter=>Kind::SphereDiameter,Self::TorusMajorDiameter=>Kind::TorusMajorDiameter,
        Self::TorusMinorDiameter=>Kind::TorusMinorDiameter,Self::SurfaceProfileWidth{..}=>Kind::SurfaceProfileWidth}}
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Query{
    pub id:String,pub face:FaceKey,pub occt_tshape_id:u64,pub characteristic:Characteristic,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{pub document_key:String,pub catalog:Catalog,pub context:Context,pub queries:Vec<Query>}
#[derive(Debug,Serialize)]
pub struct Suggestion{
    pub id:String,pub face:FaceKey,pub occt_tshape_id:u64,pub characteristic:Characteristic,
    pub characteristic_unit:&'static str,pub nominal_lookup_size:f64,
    pub nominal_characteristic:Option<f64>,pub geometric_error_mm:f64,
    pub standard_rule:Option<StandardRule>,pub suggested_absolute_size_limits:Option<[f64;2]>,
    pub process_rule:Option<ProcessRule>,pub observed_process_range_inside_suggested_deviation:Option<bool>,
    /// Geometry-to-effect mapping is a hint only, not an approved propagation binding.
    pub radius_effect_hint:Option<crate::parametric_propagation::Effect>,
    pub requires_engineering_confirmation:bool,pub status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub catalog_id:String,pub catalog_revision:String,pub suggestions:Vec<Suggestion>,
    pub basis:&'static str,
}
fn nominal(p:&WorldPatch,scale:f64,c:&Characteristic)->Result<(f64,Option<f64>),String>{
    let result=match (&p.patch.surface,c){
        (Surface::Cone{radius,semi_angle,..},Characteristic::ConeSectionDiameter{v,section_evidence})
            if v.is_finite()&&*v>=p.patch.v[0]&&*v<=p.patch.v[1]&&present(section_evidence)=>2.0*(radius+v*semi_angle.tan())*scale,
        (Surface::Cone{semi_angle,..},Characteristic::ConeSemiAngle)=>semi_angle.abs(),
        (Surface::Sphere{radius,..},Characteristic::SphereDiameter)=>2.0*radius*scale,
        (Surface::Torus{major,..},Characteristic::TorusMajorDiameter)=>2.0*major*scale,
        (Surface::Torus{minor,..},Characteristic::TorusMinorDiameter)=>2.0*minor*scale,
        (_,Characteristic::SurfaceProfileWidth{reference_size_mm,selection_evidence}) if present(selection_evidence)=>*reference_size_mm,
        _=>return Err("characteristic incompatible with current face or missing section/reference evidence".into())
    };
    if !finite(result)||result<=0.0{return Err("invalid positive nominal lookup magnitude".into())}
    Ok((result,(c.kind()!=Kind::SurfaceProfileWidth).then_some(result)))
}
pub fn suggest(exchange:&Exchange,r:&Request)->Result<Report,String>{
    validate(&r.catalog)?;
    if r.document_key!=exchange.document_key||r.context.document_key!=exchange.document_key||
        r.queries.is_empty()||r.queries.len()>4096{return Err("invalid parametric knowledge request revision or size".into())}
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let mut ctx=BTreeMap::new();let mut ids=BTreeSet::new();let mut suggestions=Vec::new();
    for c in &r.context.occurrences{
        if ![&c.occurrence_key,&c.process,&c.material,&c.grade].iter().all(|s|present(s))||
            ctx.insert(c.occurrence_key.as_str(),c).is_some()||!exchange.occurrences.iter().any(|o|o.occurrence_key==c.occurrence_key){
            return Err("unknown or duplicate process context".into())
        }
    }
    for q in &r.queries{
        if !present(&q.id)||!ids.insert(&q.id){return Err("duplicate or empty knowledge query ID".into())}
        let p=patches.iter().find(|p|p.key==q.face&&p.occt_tshape_id==q.occt_tshape_id).ok_or("knowledge query native face mismatch")?;
        let scale=exchange.occurrences.iter().find(|o|o.occurrence_key==q.face.occurrence_key)
            .and_then(|o|o.scale_to_mm).ok_or("missing occurrence scale")?;
        let kind=q.characteristic.kind();
        let (n,actual)=nominal(p,scale,&q.characteristic)?;
        let context=ctx.get(q.face.occurrence_key.as_str()).copied();
        let standard=context.and_then(|c|r.catalog.standard_rules.iter().find(|s|s.applicability.matches(kind,c,n)));
        let process=context.and_then(|c|r.catalog.process_rules.iter().find(|s|s.applicability.matches(kind,c,n)));
        let dev=standard.and_then(|s|match &s.specification{Specification::SignedDeviation{lower,upper}=>Some([*lower,*upper]),_=>None});
        let limits=if let Some(([lo,hi],n))=dev.zip(actual){
            let l=[n+lo,n+hi];if l.iter().any(|x|!finite(*x))||l[0]<=0.0||
                (kind==Kind::ConeSemiAngle&&l[1]>=std::f64::consts::FRAC_PI_2){return Err("suggested characteristic limits are physically invalid".into())}
            Some(l)
        }else{None};
        let within=dev.zip(process).map(|(d,p)|p.observed_signed_offset_range[0]>=d[0]&&p.observed_signed_offset_range[1]<=d[1]);
        let hint=if dev.is_some(){match kind{
            Kind::ConeSectionDiameter|Kind::SphereDiameter|Kind::TorusMajorDiameter=>Some(crate::parametric_propagation::Effect::PrimaryRadius{mm_per_unit:0.5}),
            Kind::TorusMinorDiameter=>Some(crate::parametric_propagation::Effect::TorusMinorRadius{mm_per_unit:0.5}),
            _=>None,
        }}else{None};
        suggestions.push(Suggestion{id:q.id.clone(),face:q.face.clone(),occt_tshape_id:q.occt_tshape_id,
            characteristic:q.characteristic.clone(),characteristic_unit:kind.units(),nominal_lookup_size:n,nominal_characteristic:actual,
            geometric_error_mm:p.geometric_error_mm,standard_rule:standard.cloned(),suggested_absolute_size_limits:limits,
            process_rule:process.cloned(),observed_process_range_inside_suggested_deviation:within,radius_effect_hint:hint,
            requires_engineering_confirmation:true,status:if context.is_none(){"missing_process_context"}else if standard.is_none(){"no_matching_standard_rule"}
                else{"catalog_suggestion_requires_review"}});
    }
    Ok(Report{document_key:exchange.document_key.clone(),catalog_id:r.catalog.id.clone(),catalog_revision:r.catalog.revision.clone(),
        suggestions,basis:"Explicit supplied standard/company clauses and process observations matched by characteristic, material, process, grade and nominal interval. No table is embedded or inferred. Profile width is not a centered offset; nominal geometry and process observations do not establish design intent, distribution, Cpk or approved GD&T."})
}
