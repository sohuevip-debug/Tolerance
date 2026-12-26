//! Reviewed multi-loop ideal mate model with shared diameter and axis errors.
//! The radial clearance expression uses first-order projected axis sections,
//! not a general skew-cylinder collision or ISO/ASME conformance test.
use crate::{contact::{self,TrimInput},fit::{self,CylinderTrimInput,FitPolicy},mate_sdt::{self,Input,Measurement},mobility::{self,MobilityScenario},relations::{dot,sub}};
use serde::Deserialize;
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::{mixed::{self,Affine,Constraint,Process},multi_allocation,sdt};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Diameter{
    pub face:FaceKey,pub confirmed:bool,pub source:String,
    pub diameter_limits_mm:[f64;2],
    /// Same order as inputs; signed diameter change in mm per variable unit.
    pub coefficients_mm_per_unit:Vec<f64>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FitTarget{
    pub id:String,pub hole:FaceKey,pub shaft:FaceKey,pub confirmed:bool,pub source:String,
    pub minimum_projected_radial_clearance_mm:f64,pub maximum_axis_position_diameter_mm:Option<f64>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub mobility:MobilityScenario,pub reviewer:String,pub source:String,
    pub unassigned_rows_are_ideal:bool,pub inputs:Vec<Input>,
    pub planar_measurements:Vec<Measurement>,pub diameters:Vec<Diameter>,pub fits:Vec<FitTarget>,
    pub max_linear_rotation_rad:f64,pub process:Option<Process>,
}
fn affine(report:&sdt::Report,i:usize)->Affine{Affine{nominal:report.outputs[i].nominal_mm,coefficients:report.jacobian_mm_per_unit[i].clone()}}
fn finite_limits(x:[f64;2])->bool{x[0].is_finite()&&x[1].is_finite()&&x[0]<=x[1]}
pub fn evaluate(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&Scenario,policy:Option<&multi_allocation::Policy>)->Result<Value,String>{
    if s.reviewer.trim().is_empty()||s.source.trim().is_empty()||!s.unassigned_rows_are_ideal||
        s.inputs.is_empty()||s.inputs.len()>128||s.diameters.len()>64||s.fits.len()>16||
        s.planar_measurements.len().saturating_add(s.fits.len()*4)>64||
        s.planar_measurements.is_empty()&&s.fits.is_empty(){return Err("invalid reviewed joint scenario or probe budget".into())}
    let system=mobility::system(scene,planes,cylinders,&s.mobility)?;
    let fit_report=fit::discover(scene,cylinders,FitPolicy::default())?;
    if fit_report.truncated{return Err("incomplete finite fit evidence".into())}
    let face_map:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let bands:BTreeMap<_,_>=cylinders.cylinders.iter().filter(|x|x.exact_full_band).map(|x|(&x.face,x)).collect();
    let trim:BTreeMap<_,_>=planes.planar_patches.iter().filter(|p|p.exact_single_convex_loop).map(|p|(&p.face,p)).collect();
    let mut sizes=BTreeMap::<&FaceKey,Affine>::new();let mut constraints=Vec::new();let mut size_trace=Vec::new();
    for (i,d) in s.diameters.iter().enumerate(){
        if !d.confirmed||d.source.trim().is_empty()||!finite_limits(d.diameter_limits_mm)||d.diameter_limits_mm[0]<=0.||
            d.coefficients_mm_per_unit.len()!=s.inputs.len()||d.coefficients_mm_per_unit.iter().any(|x|!x.is_finite()){
            return Err("invalid reviewed diameter model".into())
        }
        if !bands.contains_key(&d.face){return Err("diameter requires finite full cylindrical band".into())}
        let f=face_map.get(&d.face).ok_or("unknown diameter face")?;
        let AnalyticSurface::Cylinder(c)=&f.surface else{return Err("diameter face not cylinder".into())};
        let nominal=2.*c.radius_mm;
        let minimum=nominal+d.coefficients_mm_per_unit.iter().zip(&s.inputs).map(|(a,v)|(a*v.variable.lower).min(a*v.variable.upper)).sum::<f64>();
        if !nominal.is_finite()||!minimum.is_finite()||minimum<=0.{return Err("diameter interval contains nonphysical size".into())}
        let value=Affine{nominal,coefficients:d.coefficients_mm_per_unit.clone()};
        if sizes.insert(&d.face,value.clone()).is_some(){return Err("duplicate physical diameter model".into())}
        let id=format!("diameter-{i}");
        constraints.push(Constraint::Interval{id:id.clone(),value,limits:d.diameter_limits_mm});
        size_trace.push(json!({"id":id,"face":d.face,"source":d.source,"nominal_diameter_mm":nominal,"limits_mm":d.diameter_limits_mm}));
    }
    for (i,input) in s.inputs.iter().enumerate(){
        if input.channels.is_empty()&&!sizes.values().any(|a|a.coefficients[i]!=0.){return Err("unused variable without mate or diameter binding".into())}
    }
    let mut probes=Vec::new();let mut used=BTreeSet::new();let mut measurement_trace=Vec::new();
    for q in &s.planar_measurements{
        if !q.confirmed||q.id.trim().is_empty()||!used.insert(&q.id)||q.a==q.b||!q.limits_mm.is_some_and(finite_limits){return Err("invalid reviewed planar measurement or missing limits".into())}
        for (k,p) in [(&q.a,q.point_a_mm),(&q.b,q.point_b_mm)]{
            let f=face_map.get(k).ok_or("unknown planar measurement face")?;
            let AnalyticSurface::Plane(a)=&f.surface else{return Err("planar measurement not on plane".into())};
            let patch=trim.get(k).ok_or("missing finite planar trim")?;
            let dist=dot(a.normal,sub(p,a.point_mm));
            if !dist.is_finite()||dist.abs()>f.geometric_error_mm.max(1e-9){return Err("measurement off planar support".into())}
            let(u,v)=contact::basis(a.normal).ok_or("invalid planar basis")?;
            let poly=contact::checked_polygon(contact::project(&patch.vertices_mm,patch.vertices_mm[0],u,v))?;
            let xy=contact::project(&[p],patch.vertices_mm[0],u,v)[0];
            for i in 0..poly.len(){
                let x=poly[i];let y=poly[(i+1)%poly.len()];let side=(y[0]-x[0])*(xy[1]-x[1])-(y[1]-x[1])*(xy[0]-x[0]);
                if !side.is_finite()||side<0.{return Err("measurement outside finite trim".into())}
            }
        }
        let id=format!("planar-{}",probes.len());
        measurement_trace.push(json!({"id":id,"functional_id":q.id,"a":q.a,"b":q.b,"point_a_mm":q.point_a_mm,"point_b_mm":q.point_b_mm,"direction":q.direction}));
        probes.push(Measurement{id,a:q.a.clone(),b:q.b.clone(),confirmed:true,point_a_mm:q.point_a_mm,point_b_mm:q.point_b_mm,direction:q.direction,limits_mm:q.limits_mm});
    }
    let mut fit_keys=BTreeSet::new();let mut fit_trace=Vec::new();let mut fit_indices=Vec::new();
    for (i,f) in s.fits.iter().enumerate(){
        if !f.confirmed||f.id.trim().is_empty()||!used.insert(&f.id)||f.source.trim().is_empty()||
            !fit_keys.insert((&f.hole,&f.shaft))||!f.minimum_projected_radial_clearance_mm.is_finite()||
            f.maximum_axis_position_diameter_mm.is_some_and(|v|!v.is_finite()||v<0.){return Err("invalid reviewed joint fit target".into())}
        let evidence=fit_report.candidates.iter().find(|x|x.hole==f.hole&&x.shaft==f.shaft).ok_or("missing finite fit evidence")?;
        let hs=sizes.get(&f.hole).ok_or("hole diameter model required")?;let ss=sizes.get(&f.shaft).ok_or("shaft diameter model required")?;
        let h=face_map.get(&f.hole).ok_or("unknown hole")?;let a=face_map.get(&f.shaft).ok_or("unknown shaft")?;
        let (AnalyticSurface::Cylinder(hc),AnalyticSurface::Cylinder(ac))=(&h.surface,&a.surface)else{return Err("not a cylindrical pair".into())};
        let n=hc.axis_direction;let slope=dot(n,ac.axis_direction);
        if !slope.is_finite()||slope.abs()<1.-1e-10{return Err("joint fit requires nominal parallel axes".into())}
        let (u,v)=contact::basis(n).ok_or("invalid radial basis")?;
        let span=|key:&FaceKey|->Result<[f64;2],String>{
            let band=bands.get(key).ok_or("missing full band")?;
            let [x,y]=band.axis_endpoints_mm.map(|p|dot(sub(p,hc.axis_point_mm),n));
            if !x.is_finite()||!y.is_finite(){return Err("nonfinite band projection".into())}Ok([x.min(y),x.max(y)])
        };
        let hspan=span(&f.hole)?;let sspan=span(&f.shaft)?;let lo=hspan[0].max(sspan[0]);let hi=hspan[1].min(sspan[1]);
        if hi<=lo{return Err("no common axial span".into())}
        let first=probes.len();
        for (j,z) in [lo,hi].into_iter().enumerate(){
            let station=(z-dot(sub(ac.axis_point_mm,hc.axis_point_mm),n))/slope;
            let pa=std::array::from_fn(|k|hc.axis_point_mm[k]+z*n[k]);
            let pb=std::array::from_fn(|k|ac.axis_point_mm[k]+station*ac.axis_direction[k]);
            for (k,direction) in [u,v].into_iter().enumerate(){probes.push(Measurement{id:format!("fit-{i}-station-{j}-direction-{k}"),
                a:f.hole.clone(),b:f.shaft.clone(),confirmed:true,point_a_mm:pa,point_b_mm:pb,direction,limits_mm:None});}
        }
        let gap=Affine{nominal:(hs.nominal-ss.nominal)*0.5,coefficients:hs.coefficients.iter().zip(&ss.coefficients).map(|(h,s)|(h-s)*0.5).collect()};
        fit_indices.push((i,first,gap));
        fit_trace.push(json!({"id":f.id,"constraint_prefix":format!("fit-{i}"),"source":f.source,"finite_fit":evidence,
            "projected_overlap_stations_mm":[lo,hi],"reference_axis":n,"radial_basis":[u,v],"minimum_projected_radial_clearance_mm":f.minimum_projected_radial_clearance_mm,
            "maximum_axis_position_diameter_mm":f.maximum_axis_position_diameter_mm}));
    }
    let (measurements,residual)=mate_sdt::project(&system,&s.inputs,&probes,true)?;
    let variables:Vec<_>=s.inputs.iter().map(|i|i.variable.clone()).collect();
    let model=sdt::Scenario{variables:variables.clone(),measurements,gaussian:None,max_linear_rotation_rad:s.max_linear_rotation_rad};
    let projected=sdt::evaluate(&model)?;
    if let Some(p)=policy{
        if p.variables.len()!=variables.len()||p.variables.iter().zip(&variables).any(|(p,v)|p.id!=v.id||p.unit!=v.unit||
            !p.max_half_width.is_finite()||p.max_half_width<=0.){return Err("invalid optimization box policy".into())}
        let mut max_box=variables.clone();
        for (v,p) in max_box.iter_mut().zip(&p.variables){v.lower=-p.max_half_width;v.upper=p.max_half_width;}
        // Refuse an allocation domain that could exceed the reviewed small-angle model.
        sdt::evaluate(&sdt::Scenario{variables:max_box,measurements:model.measurements.clone(),gaussian:None,max_linear_rotation_rad:s.max_linear_rotation_rad})?;
    }
    for (i,q) in s.planar_measurements.iter().enumerate(){
        constraints.push(Constraint::Interval{id:format!("planar-{i}"),value:affine(&projected,i),limits:q.limits_mm.ok_or("missing limits")?});
    }
    for (i,first,gap) in fit_indices{
        let f=&s.fits[i];
        for (station,k) in [first,first+2].into_iter().enumerate(){
            let offset=[affine(&projected,k),affine(&projected,k+1)];
            constraints.push(Constraint::ClearanceMin{id:format!("fit-{i}-station-{station}-clearance"),gap:gap.clone(),offset:offset.clone(),
                minimum_mm:f.minimum_projected_radial_clearance_mm});
            if let Some(limit)=f.maximum_axis_position_diameter_mm{
                constraints.push(Constraint::RadialMax{id:format!("fit-{i}-station-{station}-position"),offset,limit_mm:limit/2.});
            }
        }
    }
    let result=mixed::evaluate(&variables,&constraints,s.process.as_ref(),policy)?;
    Ok(json!({"schema_version":1,"document_key":scene.document_key,"reviewer":s.reviewer,"source":s.source,"constraints":constraints,
        "constraint_system":system,"projection_equation_residual":residual,"diameter_bindings":size_trace,
        "planar_bindings":measurement_trace,"fit_bindings":fit_trace,"projected_sdt":projected,"analysis":result,
        "status":"reviewed_joint_first_order_ideal_mate_model","limitations":"fixed nominal overlap station range, projected circular sections, no finite tilt shape change, axial engagement change, contact force, deformation, collision proof or inferred GD&T"}))
}
