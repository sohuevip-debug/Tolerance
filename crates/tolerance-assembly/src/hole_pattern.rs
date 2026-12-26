//! Conservative finite full-band hole-group hypotheses, not native CAD
//! pattern history. Reuses the cylindrical sidecar validator.
use crate::{fit::{self,Band,CylinderTrimInput,MaterialSide},mobility::cross,relations::{dot,norm,sub},semantic::RankReport};
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_drafton_bridge::exchange::{FaceKey,ValidatedScene};
type P=[f64;2];
type V=[f64;3];
const EPS:f64=1e-5; // nominal geometry search policy, not a design tolerance
fn delta(a:P,b:P)->P{[a[0]-b[0],a[1]-b[1]]}
fn length(p:P)->f64{p[0].hypot(p[1])}
fn product(a:P,b:P)->f64{a[0]*b[0]+a[1]*b[1]}
fn det(a:P,b:P)->f64{a[0]*b[1]-a[1]*b[0]}
fn clusters(mut a:Vec<f64>)->Vec<f64>{
    a.sort_by(f64::total_cmp);let mut out=Vec::<f64>::new();
    for v in a{if out.last().is_none_or(|x|(v-*x).abs()>EPS){out.push(v)}}out
}
fn regular(a:&[f64])->bool{
    if a.len()<2{return false}
    let pitch=a[1]-a[0];pitch>EPS&&a.windows(2).all(|w|(w[1]-w[0]-pitch).abs()<=EPS)
}
fn classify(points:&[P])->Value{
    let mut near=(f64::INFINITY,[0.,0.]);
    for (i,a) in points.iter().enumerate(){for b in &points[i+1..]{
        let v=delta(*b,*a);let l=length(v);if l<near.0{near=(l,v)}
    }}
    if !near.0.is_finite()||near.0<=EPS{return json!({"kind":"ambiguous_coaxial_bands"})}
    let u=near.1.map(|x|x/near.0);let v=[-u[1],u[0]];
    let projected:Vec<_>=points.iter().map(|p|[product(delta(*p,points[0]),u),product(delta(*p,points[0]),v)]).collect();
    let x=clusters(projected.iter().map(|p|p[0]).collect());let y=clusters(projected.iter().map(|p|p[1]).collect());
    if y.len()==1&&x.len()==points.len()&&regular(&x){
        return json!({"kind":"linear_equal_pitch","pitch_mm":x[1]-x[0],"direction_in_pattern_plane":u})
    }
    if x.len()>1&&y.len()>1&&x.len()*y.len()==points.len()&&regular(&x)&&regular(&y){
        let mut cells=BTreeSet::new();
        for p in &projected{
            let i=x.iter().position(|a|(p[0]-a).abs()<=EPS);
            let j=y.iter().position(|a|(p[1]-a).abs()<=EPS);
            if let (Some(i),Some(j))=(i,j){cells.insert((i,j));}
        }
        if cells.len()==points.len(){return json!({"kind":"rectangular_equal_pitch_grid","columns":x.len(),"rows":y.len(),"pitch_mm":[x[1]-x[0],y[1]-y[0]],"direction_in_pattern_plane":u})}
    }
    // At least four members for a regular circular hypothesis (three always
    // define a circle). Use a widely separated chord and maximum-area third.
    if points.len()>=4{
        let a=points[0];let b=points.iter().map(|p|delta(*p,a)).max_by(|x,y|length(*x).total_cmp(&length(*y))).unwrap_or([0.;2]);
        let c=points.iter().map(|p|delta(*p,a)).max_by(|x,y|det(b,*x).abs().total_cmp(&det(b,*y).abs())).unwrap_or([0.;2]);
        let d=2.*det(b,c);
        if d.abs()>EPS*length(b){
            let bb=product(b,b);let cc=product(c,c);
            let center=[a[0]+(bb*c[1]-cc*b[1])/d,a[1]+(b[0]*cc-c[0]*bb)/d];
            let r=length(delta(a,center));
            if r.is_finite()&&r>EPS&&points.iter().all(|p|(length(delta(*p,center))-r).abs()<=EPS){
                let mut angles:Vec<_>=points.iter().map(|p|{let q=delta(*p,center);q[1].atan2(q[0]).rem_euclid(std::f64::consts::TAU)}).collect();
                angles.sort_by(f64::total_cmp);
                let step=std::f64::consts::TAU/points.len() as f64;
                if (0..angles.len()).all(|i|{
                    let d=(angles[(i+1)%angles.len()]-angles[i]).rem_euclid(std::f64::consts::TAU);
                    (d-step).abs()*r<=EPS
                }){return json!({"kind":"circular_equal_pitch","center_in_pattern_plane_mm":center,"pitch_circle_diameter_mm":2.*r,"angular_pitch_rad":step})}
            }
        }
    }
    json!({"kind":"unclassified_parallel_hole_group","minimum_center_spacing_mm":near.0})
}
fn basis(n:V)->(V,V){
    let seed=if n[0].abs()<0.8{[1.,0.,0.]}else{[0.,1.,0.]};
    let a=cross(n,seed);let u=a.map(|x|x/norm(a));(u,cross(n,u))
}
fn span(b:&Band<'_>,origin:V,n:V)->[f64;2]{
    let a=b.p.axis_endpoints_mm.map(|p|dot(sub(p,origin),n));[a[0].min(a[1]),a[0].max(a[1])]
}
pub fn discover(scene:&ValidatedScene,input:&CylinderTrimInput,rank:&RankReport,datums:&Value)->Result<Value,String>{
    if scene.document_key!=rank.document_key{return Err("pattern rank revision mismatch".into())}
    let (bands,skipped)=fit::validated_bands(scene,input)?;
    let mut scores=BTreeMap::<FaceKey,f64>::new();
    for item in &rank.candidates{
        if item.abstained||item.candidate.relation_kind!="finite_cylindrical_fit_hole_then_shaft"{continue}
        if !item.raw_score.is_finite(){return Err("nonfinite pattern semantic score".into())}
        scores.entry(item.candidate.a.clone()).and_modify(|x|*x=x.max(item.raw_score)).or_insert(item.raw_score);
    }
    let mut groups=BTreeMap::<&str,Vec<&Band<'_>>>::new();
    for b in &bands{if b.p.material_side==MaterialSide::OutsideRadius{
        groups.entry(b.p.face.occurrence_key.as_str()).or_default().push(b);
    }}
    let mut candidates=Vec::new();let mut omissions=Vec::new();let mut singleton=0usize;
    for (occ,rows) in groups{
        if rows.len()>128{omissions.push(json!({"occurrence_key":occ,"reason":"occurrence_hole_budget","bands":rows.len()}));continue}
        let mut used=vec![false;rows.len()];
        for i in 0..rows.len(){
            if used[i]{continue}used[i]=true;
            let anchor=rows[i];let n=anchor.c.axis_direction;let origin=anchor.c.axis_point_mm;let(u,v)=basis(n);
            let mut ids=vec![i];let mut overlap=span(anchor,origin,n);
            for j in i+1..rows.len(){
                if used[j]{continue}
                let b=rows[j];
                if norm(cross(n,b.c.axis_direction))>1e-10||(anchor.c.radius_mm-b.c.radius_mm).abs()>EPS{continue}
                let limits=span(b,origin,n);
                let both=[overlap[0].max(limits[0]),overlap[1].min(limits[1])];
                if both[1]-both[0]<=EPS{continue}
                used[j]=true;ids.push(j);overlap=both;
            }
            if ids.len()<2{singleton+=1;continue}
            if ids.len()>32||candidates.len()>=128{omissions.push(json!({"occurrence_key":occ,"reason":"pattern_member_or_output_budget","bands":ids.len()}));continue}
            let points:Vec<_>=ids.iter().map(|&j|{let p=sub(rows[j].c.axis_point_mm,origin);[dot(p,u),dot(p,v)]}).collect();
            if points.iter().flatten().chain(overlap.iter()).any(|x|!x.is_finite()||x.abs()>1e9){return Err("pattern projection outside numeric domain".into())}
            let classification=classify(&points);
            if classification["kind"]=="ambiguous_coaxial_bands"{
                omissions.push(json!({"occurrence_key":occ,"reason":"coaxial_bands_need_feature_identity","faces":ids.iter().map(|&i|&rows[i].p.face).collect::<Vec<_>>()}));continue
            }
            let members:Vec<_>=ids.iter().zip(&points).map(|(&j,p)|{
                let b=rows[j];json!({"face":b.p.face,"center_in_pattern_plane_mm":p,"nominal_diameter_mm":2.*b.c.radius_mm,
                    "nominal_axis_endpoints_mm":b.p.axis_endpoints_mm,"best_nonabstained_fit_score":scores.get(&b.p.face)})
            }).collect();
            let template_members:Vec<_>=members.iter().map(|m|json!({"face":m["face"],"confirmed":false,"observed_axis_endpoints_mm":null,
                "fixed_diameter_limit_mm":null,"floating_diameter_limit_mm":null,"material":null})).collect();
            // A compatible automatic datum draft can populate nominal
            // geometry references, but never the reviewer or confirmation.
            let datum_hint=datums["candidates"].as_array().and_then(|rows|rows.iter().find_map(|d|{
                if d["occurrence_key"].as_str()!=Some(occ){return None}
                for axis in ["x","y","z"]{
                    if let Ok(a)=serde_json::from_value::<V>(d["frame"][axis].clone()){
                        if norm(cross(a,n))<=1e-10{return Some((d["datum"].clone(),json!(axis)))}
                    }
                }
                None
            }));
            let (datum,datum_axis)=datum_hint.unwrap_or((Value::Null,Value::Null));
            candidates.push(json!({"occurrence_key":occ,"classification":classification,"origin_mm":origin,"axis":n,"u":u,"v":v,
                "common_nominal_axial_span_mm":overlap,"members":members,"requires_engineering_confirmation":true,
                "pattern_template":{"document_key":scene.document_key,"reviewer":"","source":"","observations_source":"","confirmed_common_translation":false,
                    "datum":datum,"datum_axis":datum_axis,"maximum_common_translation_mm":null,"rotation":null,"members":template_members}}));
        }
    }
    Ok(json!({"document_key":scene.document_key,"candidates":candidates,"omissions":omissions,"singleton_bands":singleton,"unsupported_trim_bands":skipped,
        "nominal_search_threshold_mm":EPS,"status":"finite_nominal_hole_group_hypotheses_not_native_pattern_history",
        "limitations":"Greedy equal-radius parallel common-span groups; pitch classification is nominal only. Coaxial ambiguous bands and over-budget groups are omitted. No inferred design tolerance or inspection data."}))
}
