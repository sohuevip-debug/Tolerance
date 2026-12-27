//! Cylindrical size-fit drafting using exact full-band/material-side evidence.
//! Diameter-specific catalogs are supplied by the caller; linear dimension
//! tables are never silently assumed applicable to holes or shafts.
use crate::{approval::Origin,catalog::{self,Catalog,Context,OccurrenceContext},contact::{self,TrimInput,ContactPolicy},fit::{self,CylinderTrimInput,FitCandidate,FitPolicy},radial::{self,RadialScenario},semantic::{self,LinearRanker}};
use serde::Deserialize;
use serde_json::{json,Value};
use std::collections::BTreeMap;
use tolerance_drafton_bridge::{exchange::{AnalyticSurface,FaceKey,ValidatedScene},nominal_radial_clearance_mm,WorldCylinder};
use tolerance_core::Deviation;
use crate::relations::{dot,sub};

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DiameterCatalogs{
    pub scope_source:String,pub hole_diameter:Catalog,pub shaft_diameter:Catalog,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub document_key:String,pub max_targets:usize,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SizeApproval{
    pub face:FaceKey,pub nominal_diameter_mm:f64,pub confirmed:bool,
    pub lower_deviation_mm:f64,pub upper_deviation_mm:f64,pub origin:Origin,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Approval{
    pub document_key:String,pub reviewer:String,pub fit_source:String,pub confirmed_fit:bool,
    pub hole_catalog_id:String,pub hole_catalog_revision:String,pub shaft_catalog_id:String,pub shaft_catalog_revision:String,
    pub scope_source:String,pub hole:SizeApproval,pub shaft:SizeApproval,pub radial_limits_mm:[f64;2],
}
fn cylinders(scene:&ValidatedScene)->BTreeMap<&FaceKey,&WorldCylinder>{
    scene.faces.iter().filter_map(|f|match &f.surface{AnalyticSurface::Cylinder(c)=>Some((&f.key,c)),_=>None}).collect()
}
fn diameter(c:&WorldCylinder)->Result<f64,String>{
    let d=2.*c.radius_mm;if !d.is_finite()||d<=0.{Err("invalid nominal diameter".into())}else{Ok(d)}
}
fn contexts<'a>(scene:&ValidatedScene,tables:&DiameterCatalogs,ctx:&'a Context)->Result<BTreeMap<&'a str,&'a OccurrenceContext>,String>{
    if tables.scope_source.trim().is_empty(){return Err("explicit diameter catalog scope evidence required".into())}
    catalog::contexts(&scene.document_key,&tables.shaft_diameter,ctx)?;
    catalog::contexts(&scene.document_key,&tables.hole_diameter,ctx)
}
fn suggestion(key:&FaceKey,d:f64,table:&Catalog,ctx:&BTreeMap<&str,&OccurrenceContext>)->Value{
    let rule=ctx.get(key.occurrence_key.as_str()).and_then(|c|catalog::lookup(table,c,d));
    let rule=rule.filter(|r|d+r.lower_mm>0.&&(d+r.upper_mm).is_finite());
    let origin=rule.map(|r|json!({"kind":"catalog","rule_id":r.id,"source":r.source})).unwrap_or_else(||json!({"kind":"manual","source":""}));
    json!({"face":key,"nominal_diameter_mm":d,"confirmed":false,
        "lower_deviation_mm":rule.map(|r|r.lower_mm),"upper_deviation_mm":rule.map(|r|r.upper_mm),"origin":origin})
}
pub fn draft(scene:&ValidatedScene,planes:&TrimInput,trim:&CylinderTrimInput,request:&Request,model:&LinearRanker,tables:&DiameterCatalogs,ctx:&Context)->Result<Value,String>{
    let contacts=contact::discover(scene,planes,ContactPolicy::default())?;
    let fits=fit::discover(scene,trim,FitPolicy::default())?;
    let ranked=semantic::rank(semantic::features_with_relations(scene,model.reference_length_mm,&contacts,&fits)?,model)?;
    draft_with_fits(scene,trim,request,&ranked,tables,ctx,&fits)
}
pub(crate) fn draft_ranked(scene:&ValidatedScene,trim:&CylinderTrimInput,request:&Request,ranked:&semantic::RankReport,tables:&DiameterCatalogs,ctx:&Context)->Result<Value,String>{
    let report=fit::discover(scene,trim,FitPolicy::default())?;
    draft_with_fits(scene,trim,request,ranked,tables,ctx,&report)
}
pub(crate) fn draft_with_fits(scene:&ValidatedScene,trim:&CylinderTrimInput,request:&Request,ranked:&semantic::RankReport,tables:&DiameterCatalogs,ctx:&Context,report:&fit::FitReport)->Result<Value,String>{
    if request.document_key!=scene.document_key||request.max_targets==0||request.max_targets>100{return Err("invalid radial drafting policy".into())}
    let context=contexts(scene,tables,ctx)?;
    if report.truncated{return Err("incomplete fit evidence".into())}
    if ranked.document_key!=scene.document_key{return Err("rank revision mismatch".into())}
    let fits:BTreeMap<_,_>=report.candidates.iter().map(|f|((&f.hole,&f.shaft),f)).collect();
    let geometry=cylinders(scene);
    let bands:BTreeMap<_,_>=trim.cylinders.iter().filter(|x|x.exact_full_band).map(|x|(&x.face,x)).collect();
    let mut output=Vec::new();let mut abstained=0;let mut unsupported=0;let mut eligible=0;
    for rank in ranked.candidates.iter().filter(|r|r.candidate.relation_kind=="finite_cylindrical_fit_hole_then_shaft"){
        if rank.abstained{abstained+=1;continue}
        let f=fits.get(&(&rank.candidate.a,&rank.candidate.b)).ok_or("rank references missing finite fit")?;
        let h=geometry.get(&f.hole).ok_or("missing hole geometry")?;let s=geometry.get(&f.shaft).ok_or("missing shaft geometry")?;
        let Ok(gap)=nominal_radial_clearance_mm(h,s)else{unsupported+=1;continue};
        eligible+=1;if output.len()>=request.max_targets{continue}
        let hd=diameter(h)?;let sd=diameter(s)?;
        let a=suggestion(&f.hole,hd,&tables.hole_diameter,&context);
        let b=suggestion(&f.shaft,sd,&tables.shaft_diameter,&context);
        let band=bands.get(&f.shaft).ok_or("missing full shaft band")?;
        let [x,y]=band.axis_endpoints_mm.map(|p|dot(sub(p,s.axis_point_mm),s.axis_direction));
        if !x.is_finite()||!y.is_finite()||x==y{return Err("invalid axis position station witness".into())}
        let position_template=json!({"document_key":scene.document_key,"reviewer":"","source":"",
            "target":f.shaft,"reference":f.hole,"target_stations_mm":[x.min(y),x.max(y)],
            "diameter_limit_mm":null,"variables":[],"effects":[],"max_linear_rotation_rad":null,"material":null});
        output.push(json!({"id":format!("fit-{}",output.len()+1),"fit":f,"semantic_score":rank.raw_score,
            "nominal_radial_clearance_mm":gap,"nominal_diametral_clearance_mm":hd-sd,
            "status":"unconfirmed_size_fit_hypothesis","axis_position_template":position_template,"axis_position_status":"suggested_shaft_axis_hole_reference_full_band_requires_datum_review","approval_template":{"document_key":scene.document_key,
                "reviewer":"","fit_source":"","confirmed_fit":false,"hole_catalog_id":tables.hole_diameter.catalog_id,
                "hole_catalog_revision":tables.hole_diameter.revision,"shaft_catalog_id":tables.shaft_diameter.catalog_id,
                "shaft_catalog_revision":tables.shaft_diameter.revision,"scope_source":tables.scope_source,
                "hole":a,"shaft":b,"radial_limits_mm":null}}));
    }
    Ok(json!({"schema_version":1,"document_key":scene.document_key,"model_id":ranked.model_id,"training_data_id":ranked.training_data_id,
        "score_semantics":ranked.score_semantics,"fit_pairs_checked":report.checked_pairs,
        "abstained_fit_count":abstained,"unsupported_coaxial_size_count":unsupported,
        "eligible_fit_count":eligible,"returned_count":output.len(),"truncated_by_output_budget":eligible>output.len(),
        "targets":output,"status":"radial_size_drafts_only_no_iso_fit_class_or_limits_inferred"}))
}
fn size_check(a:&SizeApproval,d:f64,table:&Catalog,ctx:&BTreeMap<&str,&OccurrenceContext>)->Result<[f64;2],String>{
    if !a.confirmed||a.nominal_diameter_mm!=d{return Err("stale or unconfirmed diameter".into())}
    let dev=Deviation{lower_mm:a.lower_deviation_mm,upper_mm:a.upper_deviation_mm};
    dev.validate().map_err(|e|format!("{e:?}"))?;
    if d+dev.lower_mm<=0.||!(d+dev.upper_mm).is_finite(){return Err("nonphysical diameter tolerance interval".into())}
    match &a.origin{
        Origin::Manual{source} if !source.trim().is_empty()=>{},
        Origin::Catalog{rule_id,source}=>{
            let r=ctx.get(a.face.occurrence_key.as_str()).and_then(|c|catalog::lookup(table,c,d)).ok_or("no current diameter rule")?;
            if &r.id!=rule_id||&r.source!=source||r.lower_mm!=dev.lower_mm||r.upper_mm!=dev.upper_mm{return Err("diameter catalog snapshot mismatch".into())}
        }
        _=>return Err("missing diameter evidence".into()),
    }
    Ok([dev.lower_mm,dev.upper_mm])
}
pub fn evaluate(scene:&ValidatedScene,trim:&CylinderTrimInput,tables:&DiameterCatalogs,ctx:&Context,a:&Approval)->Result<Value,String>{
    if a.document_key!=scene.document_key||!a.confirmed_fit||a.reviewer.trim().is_empty()||a.fit_source.trim().is_empty()||
        a.scope_source!=tables.scope_source||a.hole_catalog_id!=tables.hole_diameter.catalog_id||
        a.hole_catalog_revision!=tables.hole_diameter.revision||a.shaft_catalog_id!=tables.shaft_diameter.catalog_id||
        a.shaft_catalog_revision!=tables.shaft_diameter.revision{return Err("stale or incomplete fit approval metadata".into())}
    let context=contexts(scene,tables,ctx)?;
    let report=fit::discover(scene,trim,FitPolicy::default())?;
    if report.truncated{return Err("incomplete fit evidence".into())}
    let f:&FitCandidate=report.candidates.iter().find(|f|f.hole==a.hole.face&&f.shaft==a.shaft.face).ok_or("no current finite hole/shaft evidence")?;
    let geometry=cylinders(scene);
    let hd=diameter(geometry.get(&a.hole.face).ok_or("missing hole")?)?;
    let sd=diameter(geometry.get(&a.shaft.face).ok_or("missing shaft")?)?;
    let h=size_check(&a.hole,hd,&tables.hole_diameter,&context)?;
    let s=size_check(&a.shaft,sd,&tables.shaft_diameter,&context)?;
    let result=radial::evaluate(scene,&RadialScenario{document_key:scene.document_key.clone(),hole:a.hole.face.clone(),shaft:a.shaft.face.clone(),
        confirmed_fit:true,hole_diameter_deviation:h,shaft_diameter_deviation:s,hole_diameter_sigma_mm:None,shaft_diameter_sigma_mm:None,
        radial_limits_mm:Some((a.radial_limits_mm[0],a.radial_limits_mm[1]))})?;
    let classification=if result.worst_min_mm>0.{"positive_clearance"}else if result.worst_max_mm<0.{"negative_clearance_interference_size"}else if result.worst_min_mm<0.&&result.worst_max_mm>0.{"transition_size_interval"}else{"zero_clearance_boundary"};
    Ok(json!({"document_key":scene.document_key,"reviewer":a.reviewer,"fit_source":a.fit_source,"fit":f,
        "nominal_radial_clearance_mm":result.nominal_mm,"worst_radial_interval_mm":[result.worst_min_mm,result.worst_max_mm],
        "worst_diametral_interval_mm":[2.*result.worst_min_mm,2.*result.worst_max_mm],"radial_limits_mm":a.radial_limits_mm,
        "worst_case_pass":result.worst_case_pass,"size_classification":classification,"hole_origin":a.hole.origin,
        "shaft_origin":a.shaft.origin,"hole_diameter_deviation_mm":h,"shaft_diameter_deviation_mm":s,
        "diameter_sensitivities":[0.5,-0.5],"yield":null,"status":"reviewed_coaxial_size_only_not_minimum_physical_clearance"}))
}
