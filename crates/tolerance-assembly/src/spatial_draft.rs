//! Generate finite planar measurement witnesses and a compatible linear mate
//! channel basis. Channel coordinates are mathematical, not inferred GD&T.
use crate::{contact::{self,TrimInput},fit::CylinderTrimInput,mobility::{self,MobilityScenario,ConstraintSystem},relations::{dot,norm,sub},proposal::Target};
use serde::Deserialize;
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,ValidatedScene};

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MeasurementTarget{
    pub id:String,pub source:String,pub target:Target,pub limits_mm:Option<[f64;2]>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub mobility:MobilityScenario,pub targets:Vec<MeasurementTarget>,pub max_linear_rotation_rad:f64,
}
struct BasisRow{pivot:usize,row:Vec<f64>,representation:Vec<f64>}
/// Express each original Jacobian row as a linear combination of independent
/// original rows. This lets dependent rows receive coherent RHS increments,
/// without pretending the resulting coordinates are independent process errors.
fn channel_basis(system:&ConstraintSystem)->Result<(Vec<usize>,Vec<Vec<f64>>),String>{
    let a=&system.normalized_jacobian;let d=system.free_occurrences.len()*6;
    if a.len()>256||d>192||a.iter().any(|r|r.len()!=d){return Err("spatial draft basis budget exceeded".into())}
    let mut basis=Vec::<BasisRow>::new();let mut independent=Vec::new();let mut rows=Vec::<Vec<f64>>::new();
    for (i,original) in a.iter().enumerate(){
        let scale=original.iter().map(|x|x.abs()).fold(0.0_f64,f64::max);
        let mut v=original.clone();let mut c=vec![0.;basis.len()];
        for b in &basis{
            let factor=v[b.pivot];
            for (x,y) in v.iter_mut().zip(&b.row){*x-=factor*y}
            for (x,y) in c.iter_mut().zip(&b.representation){*x+=factor*y}
        }
        if v.iter().chain(&c).any(|x|!x.is_finite()){return Err("nonfinite channel basis".into())}
        let pivot=(0..d).max_by(|&x,&y|v[x].abs().total_cmp(&v[y].abs()));
        if let Some(p)=pivot.filter(|&p|v[p].abs()>scale*1e-9&&v[p]!=0.){
            let f=v[p];let mut rep:Vec<_>=c.iter().map(|x|-x/f).collect();rep.push(1./f);
            for x in &mut v{*x/=f}
            for b in &mut basis{b.representation.push(0.)}
            for r in &mut rows{r.push(0.)}
            c=vec![0.;basis.len()+1];c[basis.len()]=1.;
            independent.push(i);basis.push(BasisRow{pivot:p,row:v,representation:rep});
        }
        rows.push(c);
    }
    if independent.len()!=system.mobility.independent_constraint_rank||independent.is_empty()||independent.len()>128{
        return Err("rank disagreement or no usable independent constraint channels".into())
    }
    for (i,row) in rows.iter().enumerate(){
        for k in 0..d{
            let predicted:f64=row.iter().zip(&independent).map(|(c,j)|c*a[*j][k]).sum();
            let scale=a[i][k].abs().max(row.iter().zip(&independent).map(|(c,j)|(c*a[*j][k]).abs()).sum::<f64>()).max(1e-12);
            if !predicted.is_finite()||(predicted-a[i][k]).abs()>1e-8*scale{return Err("channel basis reconstruction failed".into())}
        }
    }
    Ok((independent,rows))
}
pub fn build(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,r:&Request)->Result<Value,String>{
    if r.targets.is_empty()||r.targets.len()>64||!r.max_linear_rotation_rad.is_finite()||
        r.max_linear_rotation_rad<=0.||r.max_linear_rotation_rad>0.05{return Err("invalid spatial draft policy".into())}
    let system=mobility::system(scene,planes,cylinders,&r.mobility)?;
    let (independent,coeff)=channel_basis(&system)?;
    let mut inputs=Vec::new();
    let scale=|u:&str|if u=="mm"{system.reference_length_mm}else{1.};
    for (k,&idx) in independent.iter().enumerate(){
        let source=&system.rows[idx];let mut channels=Vec::new();
        for (i,row) in coeff.iter().enumerate(){
            let desc=&system.rows[i];
            let value=row[k]*scale(desc.rhs_unit)/scale(source.rhs_unit);
            if !value.is_finite(){return Err("channel unit conversion overflow".into())}
            if value!=0.{channels.push(json!({"row_id":desc.id,"rhs_unit":desc.rhs_unit,"coefficient_per_unit":value}));}
        }
        inputs.push(json!({"variable":{"id":format!("coordinate-{k}"),"unit":source.rhs_unit,"source":"","lower":null,"upper":null},"channels":channels}));
    }
    // Existing mobility call validates all trim witnesses and revisions.
    let trim:BTreeMap<_,_>=planes.planar_patches.iter().filter(|p|p.exact_single_convex_loop).map(|p|(&p.face,p)).collect();
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let mut outputs=Vec::new();let mut measurements=Vec::new();let mut ids=BTreeSet::new();
    for t in &r.targets{
        let target=&t.target;
        if t.id.trim().is_empty()||t.source.trim().is_empty()||!ids.insert(&t.id)||target.start==target.end||
            t.limits_mm.is_some_and(|x|!x[0].is_finite()||!x[1].is_finite()||x[0]>x[1]){return Err("invalid spatial target".into())}
        let n=norm(target.direction);
        if !n.is_finite()||n<1e-14{return Err("invalid spatial target direction".into())}
        let axis=target.direction.map(|x|x/n);
        let a=trim.get(&target.start).ok_or("missing finite start trim")?;let b=trim.get(&target.end).ok_or("missing finite end trim")?;
        let fa=faces.get(&target.start).ok_or("missing start face")?;let fb=faces.get(&target.end).ok_or("missing end face")?;
        let (AnalyticSurface::Plane(pa),AnalyticSurface::Plane(pb))=(&fa.surface,&fb.surface)else{return Err("spatial target must bind planar endpoints".into())};
        if norm(mobility::cross(pa.normal,axis))>1e-10||norm(mobility::cross(pb.normal,axis))>1e-10{return Err("spatial draft supports normal-direction parallel planes only".into())}
        let (u,v)=contact::basis(axis).ok_or("invalid measurement basis")?;
        let origin=a.vertices_mm[0];
        let ap=contact::checked_polygon(contact::project(&a.vertices_mm,origin,u,v))?;
        let bp=contact::checked_polygon(contact::project(&b.vertices_mm,origin,u,v))?;
        let area=contact::overlap(ap.clone(),&bp)?;
        if area<=1e-8{return Err("no positive finite measurement overlap".into())}
        let poly=contact::intersection(ap,&bp)?;
        if poly.len()<3{return Err("degenerate measurement overlap".into())}
        // A convex combination of intersection vertices lies in the overlap.
        let xy:[f64;2]=std::array::from_fn(|j|poly.iter().map(|q|q[j]/poly.len() as f64).sum());
        let base=std::array::from_fn(|j|origin[j]+u[j]*xy[0]+v[j]*xy[1]);
        let point=|p:[f64;3],normal:[f64;3]|{
            let lambda=dot(normal,sub(p,base))/dot(normal,axis);
            std::array::from_fn(|j|base[j]+lambda*axis[j])
        };
        let aa:[f64;3]=point(pa.point_mm,pa.normal);let bb:[f64;3]=point(pb.point_mm,pb.normal);
        let nominal=dot(axis,sub(bb,aa));
        if !nominal.is_finite()||aa.iter().chain(&bb).any(|x|!x.is_finite())||
            dot(pa.normal,sub(aa,pa.point_mm)).abs()>fa.geometric_error_mm.max(1e-9)||
            dot(pb.normal,sub(bb,pb.point_mm)).abs()>fb.geometric_error_mm.max(1e-9){return Err("spatial witness projection overflow or off support".into())}
        outputs.push(json!({"id":t.id,"source":t.source,"overlap_area_mm2":area,"nominal_mm":nominal,"point_a_mm":aa,"point_b_mm":bb,"target":target}));
        measurements.push(json!({"id":t.id,"a":target.start,"b":target.end,"confirmed":false,"point_a_mm":aa,"point_b_mm":bb,"direction":axis,"limits_mm":t.limits_mm}));
    }
    Ok(json!({"schema_version":1,"document_key":scene.document_key,"status":"unapproved_spatial_kinematic_draft",
        "constraint_system":system,"independent_row_indices":independent,"row_dependency_coefficients":coeff,
        "measurements":outputs,"mate_sdt_template":{"mobility":r.mobility,"reviewer":"","unassigned_rows_are_ideal":false,
        "inputs":inputs,"measurements":measurements,"gaussian":null,"max_linear_rotation_rad":r.max_linear_rotation_rad},
        "limitations":"coordinate basis is kinematic, not inferred manufacturing GD&T; free motions may make output unobservable; no process model or automatic approval"}))
}
