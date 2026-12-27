//! B-Rep parametric near-contact discovery. Bounds prune support-cell pairs;
//! neither a small nominal distance nor opposed normals establishes a mate.
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
use tolerance_drafton_bridge::{exchange::{Exchange,FaceKey},parametric::{self,WorldPatch,Sample},trim_domain::CellClass};
type V=[f64;3];
pub(crate) fn sub(a:V,b:V)->V{std::array::from_fn(|i|a[i]-b[i])}
pub(crate) fn add(a:V,b:V)->V{std::array::from_fn(|i|a[i]+b[i])}
pub(crate) fn norm(a:V)->f64{a[0].hypot(a[1]).hypot(a[2])}
pub(crate) fn dot(a:V,b:V)->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub document_key:String,
    /// Explicit pairs, or empty to discover across all reviewed occurrences.
    #[serde(default)]pub pairs:Vec<Pair>,
    pub max_gap_mm:f64,
    pub max_opposition_error_rad:f64,
    pub target_cell_radius_mm:f64,
    pub max_depth:u8,
    pub max_pairs:usize,
    pub max_visits:usize,
    pub max_candidates_per_pair:usize,
}
#[derive(Clone,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Pair{pub a:FaceKey,pub b:FaceKey}
#[derive(Clone,Copy,Debug,Serialize)]
pub struct UvBox{pub u:[f64;2],pub v:[f64;2]}
impl UvBox{
    fn center(self)->[f64;2]{[self.u[0]+(self.u[1]-self.u[0])*0.5,self.v[0]+(self.v[1]-self.v[0])*0.5]}
    fn split(self,j:usize)->Option<[Self;2]>{
        let mut a=self;let mut b=self;
        let m=self.center()[j];
        let r=if j==0{self.u}else{self.v};
        if m<=r[0]||m>=r[1]{return None}
        if j==0{a.u[1]=m;b.u[0]=m}else{a.v[1]=m;b.v[0]=m}
        Some([a,b])
    }
}
#[derive(Clone,Copy)]
struct Cell{uv:UvBox,center:Sample,radius:f64,normal_radius:f64,class:CellClass,split_axis:usize}
fn cell(p:&WorldPatch,uv:UvBox)->Result<Option<Cell>,String>{
    let class=p.patch.trim_domain.as_ref().map_or(CellClass::Boundary,|d|d.classify_cell(uv.u,uv.v));
    if class==CellClass::Outside{return Ok(None)}
    let [u,v]=uv.center();
    let center=p.sample(u,v).map_err(|e|format!("invalid contact sample: {e:?}"))?;
    let b=p.bounds();
    if b.point.iter().chain(b.normal.iter()).any(|q|!q.is_finite()||*q<0.0){return Err("invalid contact derivative bounds".into())}
    let widths=[(u-uv.u[0]).max(uv.u[1]-u),(v-uv.v[0]).max(uv.v[1]-v)];
    let r=[b.point[0]*widths[0],b.point[1]*widths[1]];
    let nr=[b.normal[0]*widths[0],b.normal[1]*widths[1]];
    let radius=r[0]+r[1];let normal_radius=(nr[0]+nr[1]).min(2.0);
    if !radius.is_finite()||!normal_radius.is_finite(){return Err("nonfinite cell enclosure".into())}
    Ok(Some(Cell{uv,center,radius,normal_radius,class,split_axis:(r[1]>r[0]) as usize}))
}
#[derive(Clone,Debug,Serialize)]
pub struct Candidate{
    pub a_uv:UvBox,pub b_uv:UvBox,
    pub a_center_uv:[f64;2],pub b_center_uv:[f64;2],
    pub a_point_mm:V,pub b_point_mm:V,pub a_normal:V,pub b_normal:V,
    pub center_distance_mm:f64,
    /// Conditional bounds over the two enclosing cells, not minimum clearance.
    pub distance_bound_mm:[f64;2],
    pub opposition_chord_bound:[f64;2],
    pub signed_center_gap_mm:f64,
    pub a_boundary_or_unverified:bool,pub b_boundary_or_unverified:bool,
    pub resolution_reached:bool,
}
#[derive(Debug,Serialize)]
pub struct PairReport{
    pub pair:Pair,pub a_occt_tshape_id:u64,pub b_occt_tshape_id:u64,
    pub visited:usize,pub pruned:usize,pub unresolved_leaves:usize,
    pub candidates:Vec<Candidate>,pub omitted_candidates:usize,pub incomplete:bool,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub basis:&'static str,
    pub pairs:Vec<PairReport>,pub omitted_pairs:usize,pub incomplete:bool,
    /// Root-enclosure disqualifications in automatic mode; not omitted pairs.
    pub root_pruned_pairs:usize,
    pub eligible_pairs:usize,
}
fn run_pair(a:&WorldPatch,b:&WorldPatch,r:&Request,remaining:&mut usize)->Result<PairReport,String>{
    let mut out=PairReport{pair:Pair{a:a.key.clone(),b:b.key.clone()},a_occt_tshape_id:a.occt_tshape_id,b_occt_tshape_id:b.occt_tshape_id,
        visited:0,pruned:0,unresolved_leaves:0,candidates:vec![],omitted_candidates:0,incomplete:false};
    let root=|p:&WorldPatch|UvBox{u:p.patch.u,v:p.patch.v};
    let mut stack=vec![(root(a),root(b),0u8)];
    let chord_limit=2.0*(r.max_opposition_error_rad*0.5).sin();
    let errors=a.geometric_error_mm+b.geometric_error_mm;
    while let Some((ua,ub,depth))=stack.pop(){
        if *remaining==0{out.incomplete=true;break}
        *remaining-=1;out.visited+=1;
        let (Some(ca),Some(cb))=(cell(a,ua)?,cell(b,ub)?) else{out.pruned+=1;continue};
        let delta=sub(cb.center.point_mm,ca.center.point_mm);
        let dist=norm(delta);
        let rad=ca.radius+cb.radius+errors;
        let chord=norm(add(ca.center.normal,cb.center.normal));
        let nr=ca.normal_radius+cb.normal_radius;
        let bounds=[(dist-rad).max(0.0),dist+rad];
        let opposition=[(chord-nr).max(0.0),(chord+nr).min(2.0)];
        if bounds.iter().chain(opposition.iter()).any(|x|!x.is_finite()){return Err("contact enclosure overflow".into())}
        if bounds[0]>r.max_gap_mm||opposition[0]>chord_limit{out.pruned+=1;continue}
        let resolved=ca.radius.max(cb.radius)<=r.target_cell_radius_mm;
        if !resolved&&depth<r.max_depth{
            let split_a=ca.radius>=cb.radius;
            if let Some(parts)=if split_a{ua.split(ca.split_axis)}else{ub.split(cb.split_axis)}{
                for part in parts{stack.push(if split_a{(part,ub,depth+1)}else{(ua,part,depth+1)});}
                continue
            }
        }
        out.unresolved_leaves+=(!resolved) as usize;
        let candidate=Candidate{a_uv:ua,b_uv:ub,a_center_uv:ua.center(),b_center_uv:ub.center(),
            a_point_mm:ca.center.point_mm,b_point_mm:cb.center.point_mm,a_normal:ca.center.normal,b_normal:cb.center.normal,
            center_distance_mm:dist,distance_bound_mm:bounds,opposition_chord_bound:opposition,
            signed_center_gap_mm:dot(delta,ca.center.normal),a_boundary_or_unverified:ca.class!=CellClass::Inside,
            b_boundary_or_unverified:cb.class!=CellClass::Inside,resolution_reached:resolved};
        if out.candidates.len()<r.max_candidates_per_pair{out.candidates.push(candidate)}
        else{
            out.omitted_candidates+=1;
            // Keep best center-distance candidates for interactive review.
            if let Some((i,worst))=out.candidates.iter().enumerate().max_by(|(_,a),(_,b)|a.center_distance_mm.total_cmp(&b.center_distance_mm)){
                if candidate.center_distance_mm<worst.center_distance_mm{out.candidates[i]=candidate}
            }
        }
    }
    out.candidates.sort_by(|x,y|x.center_distance_mm.total_cmp(&y.center_distance_mm));
    Ok(out)
}
pub fn discover(exchange:&Exchange,r:&Request)->Result<Report,String>{
    if exchange.document_key!=r.document_key||!r.max_gap_mm.is_finite()||r.max_gap_mm<0.0||
        !r.max_opposition_error_rad.is_finite()||r.max_opposition_error_rad<0.0||r.max_opposition_error_rad>std::f64::consts::PI||
        !r.target_cell_radius_mm.is_finite()||r.target_cell_radius_mm<=0.0||r.max_depth>32||
        !(1..=4096).contains(&r.max_pairs)||!(1..=1_000_000).contains(&r.max_visits)||
        !(1..=256).contains(&r.max_candidates_per_pair)||r.pairs.len()>4096{return Err("invalid contact search policy".into())}
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    if patches.len()>512{return Err("parametric contact patch budget exceeded".into())}
    let mut pairs=Vec::new();let mut omitted=0usize;let mut used=BTreeSet::new();
    let mut root_pruned=0usize;let mut eligible:usize=0;
    let automatic=r.pairs.is_empty();
    if automatic{
        // The same conditional bounds used in the recursive search are valid
        // at the root. Cache once per patch and spend the pair budget only on
        // pairs that cannot be excluded by those bounds.
        let roots=patches.iter().map(|p|cell(p,UvBox{u:p.patch.u,v:p.patch.v})).collect::<Result<Vec<_>,_>>()?;
        let chord_limit=2.0*(r.max_opposition_error_rad*0.5).sin();
        let mut ranked=Vec::new();
        for i in 0..patches.len(){for j in i+1..patches.len(){
            if patches[i].key.occurrence_key==patches[j].key.occurrence_key{continue}
            let (Some(a),Some(b))=(roots[i],roots[j])else{root_pruned+=1;continue};
            let dist=norm(sub(a.center.point_mm,b.center.point_mm));
            let radius=a.radius+b.radius+(patches[i].geometric_error_mm+patches[j].geometric_error_mm);
            let opposition=norm(add(a.center.normal,b.center.normal));
            let lower=(dist-radius).max(0.0);
            let normal_lower=(opposition-(a.normal_radius+b.normal_radius)).max(0.0);
            if !dist.is_finite()||!radius.is_finite()||!opposition.is_finite(){return Err("contact root enclosure overflow".into())}
            if lower>r.max_gap_mm||normal_lower>chord_limit{root_pruned+=1;continue}
            ranked.push((i,j,lower,dist));
        }}
        ranked.sort_by(|a,b|a.2.total_cmp(&b.2).then(a.3.total_cmp(&b.3))
            .then(patches[a.0].key.cmp(&patches[b.0].key)).then(patches[a.1].key.cmp(&patches[b.1].key)));
        eligible=ranked.len();
        omitted=eligible.saturating_sub(r.max_pairs);
        pairs.extend(ranked.into_iter().take(r.max_pairs).map(|(i,j,_,_)|(i,j)));
    }else{
        for p in &r.pairs{
            let a=patches.iter().position(|f|f.key==p.a).ok_or("missing reviewed contact face A")?;
            let b=patches.iter().position(|f|f.key==p.b).ok_or("missing reviewed contact face B")?;
            if patches[a].key.occurrence_key==patches[b].key.occurrence_key||!used.insert((a.min(b),a.max(b))){return Err("duplicate or same-occurrence contact pair".into())}
            eligible+=1;
            if pairs.len()<r.max_pairs{pairs.push((a,b))}else{omitted+=1}
        }
    }
    let mut remaining=r.max_visits;let mut reports=Vec::new();
    let count=pairs.len();
    for (index,(a,b)) in pairs.into_iter().enumerate(){
        if remaining==0{omitted+=1;continue}
        // Reserve a share for later automatic pairs instead of allowing one
        // difficult NURBS pair to exhaust the entire search. Unused visits
        // carry forward. Explicit reviewed pairs keep the original order.
        let budget=if automatic{(remaining/(count-index)).max(1)}else{remaining};
        let mut local=budget;
        reports.push(run_pair(&patches[a],&patches[b],r,&mut local)?);
        remaining-=budget-local;
    }
    let incomplete=omitted>0||reports.iter().any(|p|p.incomplete||p.omitted_candidates>0||p.unresolved_leaves>0);
    Ok(Report{document_key:r.document_key.clone(),basis:"Conditional near-contact candidate search over reviewed enclosing UV domains; interval center/radius bounds and nominal normal opposition; no trim-membership proof, closest-point solution, solid interference or engineering mate confirmation",
        pairs:reports,omitted_pairs:omitted,incomplete,root_pruned_pairs:root_pruned,eligible_pairs:eligible})
}
