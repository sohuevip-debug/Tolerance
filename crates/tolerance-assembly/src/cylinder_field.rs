//! Reviewed cylindrical radial and derived-axis fields over an exact full band.
//! The modeled fields are not measurement data or minimum-zone fitting.
use crate::{contact,fit::{self,CylinderTrimInput},floating_envelope::{self,Coupling},relations::{dot,sub}};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::bounded_envelope as be;
use tolerance_drafton_bridge::exchange::{FaceKey,ValidatedScene};
type V=[f64;3];
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Offset{
    pub nominal_mm:f64,#[serde(default)]pub effects_mm_per_unit:Vec<Coupling>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Section{
    /// Fraction from native axial endpoint 0 to endpoint 1.
    pub fraction:f64,pub radial_offsets:Vec<Offset>,
    /// Explicit derived-axis offsets in the deterministic transverse basis.
    #[serde(default)]pub centerline_uv_mm:Option<[Offset;2]>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Field{
    pub id:String,pub face:FaceKey,pub source:String,pub confirmed:bool,
    pub confirmed_periodic_piecewise_bilinear_field:bool,
    /// Sorted angles in [0,2pi), starting at 0. Periodic seam is implicit.
    pub angles_rad:Vec<f64>,pub sections:Vec<Section>,
    pub roundness_limit_mm:Option<f64>,pub cylindricity_limit_mm:Option<f64>,
    pub straightness_diameter_limit_mm:Option<f64>,
    #[serde(default)]pub confirmed_derived_axis_field:bool,
}
#[derive(Debug,Serialize)]
pub struct Trace{
    pub id:String,pub face:FaceKey,pub nominal_radius_mm:f64,pub geometry_error_mm:f64,
    pub endpoints_mm:[V;2],pub radial_basis_world:[V;2],pub axial_fractions:Vec<f64>,
    pub angle_count:usize,pub roundness_slab_indices:Vec<usize>,pub cylindricity_slab_index:Option<usize>,
    pub straightness_axis_indices:Vec<usize>,pub radial_coefficients_mm_per_unit:Vec<Vec<f64>>,
    pub radial_nominal_offsets_mm:Vec<f64>,pub centerline_coefficients_mm_per_unit:Vec<[Vec<f64>;2]>,
}
fn limit(v:Option<f64>)->bool{v.is_none_or(|x|x.is_finite()&&x>=0.&&x<=1e12)}
fn affine(o:&Offset,n:usize,vars:&BTreeMap<&str,usize>,d:usize,used:&mut BTreeSet<usize>)->Result<be::Affine,String>{
    if !o.nominal_mm.is_finite()||o.nominal_mm.abs()>1e12{return Err("invalid form offset".into())}
    let mut coefficients=vec![0.;n];
    floating_envelope::apply(&o.effects_mm_per_unit,&mut coefficients,vars,d,1.,used)?;
    Ok(be::Affine{coefficients,nominal:o.nominal_mm})
}
fn pair_zone(values:&[be::Affine],width_limit_mm:f64)->be::SlabZone{
    let mut differences=Vec::new();
    for i in 0..values.len(){for j in i+1..values.len(){
        differences.push(be::Affine{nominal:values[j].nominal-values[i].nominal,coefficients:values[j].coefficients.iter().zip(&values[i].coefficients).map(|(a,b)|a-b).collect()});
    }}
    be::SlabZone{differences,width_limit_mm}
}
pub(crate) fn append(scene:&ValidatedScene,cylinders:&CylinderTrimInput,fields:&[Field],domain:&[be::Interval],
    vars:&BTreeMap<&str,usize>,d:usize,ids:&mut BTreeSet<String>,used:&mut BTreeSet<usize>,
    slabs:&mut Vec<be::SlabZone>,zones:&mut Vec<be::AxisZone>)->Result<Vec<Trace>,String>{
    if fields.len()>8{return Err("cylindrical field budget exceeded".into())}
    if fields.is_empty(){return Ok(vec![])}
    let (bands,_)=fit::validated_bands(scene,cylinders)?;
    let by_key:BTreeMap<_,_>=bands.iter().map(|b|(&b.p.face,b)).collect();
    let mut traces=Vec::new();let mut seen=BTreeSet::new();
    for f in fields{
        let a=f.angles_rad.len();let s=f.sections.len();
        if !f.confirmed||!f.confirmed_periodic_piecewise_bilinear_field||f.id.trim().is_empty()||f.source.trim().is_empty()||
            !ids.insert(f.id.clone())||!seen.insert(&f.face)||!(4..=16).contains(&a)||!(2..=8).contains(&s)||a*s>64||
            !limit(f.roundness_limit_mm)||!limit(f.cylindricity_limit_mm)||!limit(f.straightness_diameter_limit_mm)||
            (f.roundness_limit_mm.is_none()&&f.cylindricity_limit_mm.is_none()&&f.straightness_diameter_limit_mm.is_none()){
            return Err("invalid reviewed cylindrical field".into())
        }
        if f.angles_rad[0]!=0.||f.angles_rad.iter().any(|x|!x.is_finite()||*x<0.||*x>=std::f64::consts::TAU)||
            f.angles_rad.windows(2).any(|w|w[1]-w[0]<=1e-9)||
            std::f64::consts::TAU-f.angles_rad[a-1]<=1e-9||
            f.sections[0].fraction!=0.||f.sections[s-1].fraction!=1.||
            f.sections.iter().any(|q|!q.fraction.is_finite()||q.radial_offsets.len()!=a)||
            f.sections.windows(2).any(|w|w[1].fraction-w[0].fraction<=1e-9){
            return Err("cylindrical field must cover one complete periodic turn and native axial span".into())
        }
        let stra=f.straightness_diameter_limit_mm.is_some();
        if stra&&(!f.confirmed_derived_axis_field||f.sections.iter().any(|q|q.centerline_uv_mm.is_none()))||
            !stra&&f.sections.iter().any(|q|q.centerline_uv_mm.is_some()){
            return Err("derived-axis station offsets require separate reviewed straightness model".into())
        }
        let b=by_key.get(&f.face).ok_or("cylindrical field requires exact full-band geometry")?;
        let (u,v)=contact::basis(b.c.axis_direction).ok_or("invalid cylindrical field basis")?;
        let endpoints=b.p.axis_endpoints_mm.map(|p|{
            let t=dot(sub(p,b.c.axis_point_mm),b.c.axis_direction);
            std::array::from_fn(|i|b.c.axis_point_mm[i]+t*b.c.axis_direction[i])
        });
        if endpoints.iter().flatten().any(|x|!x.is_finite()){return Err("cylindrical station overflow".into())}
        let mut radial=Vec::new();let mut centers=Vec::new();let n=domain.len();
        for q in &f.sections{
            for offset in &q.radial_offsets{
                let c=affine(offset,n,vars,d,used)?;
                // Refuse a field that allows a nonphysical radius at any node,
                // even before the assembly constraints narrow its domain.
                let mut actual=c.clone();actual.nominal+=b.c.radius_mm;
                if be::affine_interval(&actual,domain)?.0<=0.{return Err("cylindrical field permits nonpositive radius".into())}
                radial.push(c);
            }
            if let Some(center)=&q.centerline_uv_mm{centers.push([affine(&center[0],n,vars,d,used)?,affine(&center[1],n,vars,d,used)?]);}
        }
        let mut rings=Vec::new();let mut global=None;let mut segments=Vec::new();
        if let Some(lim)=f.roundness_limit_mm{
            for section in radial.chunks_exact(a){rings.push(slabs.len());slabs.push(pair_zone(section,lim));}
        }
        if let Some(lim)=f.cylindricity_limit_mm{global=Some(slabs.len());slabs.push(pair_zone(&radial,lim));}
        if let Some(lim)=f.straightness_diameter_limit_mm{
            for w in centers.windows(2){segments.push(zones.len());zones.push(be::AxisZone{stations:[w[0].clone(),w[1].clone()],diameter_limit_mm:lim,material:None,gauge:None});}
        }
        traces.push(Trace{id:f.id.clone(),face:f.face.clone(),nominal_radius_mm:b.c.radius_mm,geometry_error_mm:b.error,
            endpoints_mm:endpoints,radial_basis_world:[u,v],axial_fractions:f.sections.iter().map(|q|q.fraction).collect(),angle_count:a,
            roundness_slab_indices:rings,cylindricity_slab_index:global,straightness_axis_indices:segments,
            radial_coefficients_mm_per_unit:radial.iter().map(|c|c.coefficients.clone()).collect(),
            radial_nominal_offsets_mm:radial.iter().map(|c|c.nominal).collect(),
            centerline_coefficients_mm_per_unit:centers.iter().map(|c|[c[0].coefficients.clone(),c[1].coefficients.clone()]).collect()});
    }Ok(traces)
}
