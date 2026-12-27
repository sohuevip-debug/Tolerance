//! Unapproved native support and edge evidence; never consumed by a solver.
use serde::{Deserialize,Serialize};
use crate::parametric::Surface;
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Candidate {
    pub surface:Surface,
    /// Native OCCT UV coordinates (cone V is slant length).
    pub native_u:[f64;2],
    pub native_v:[f64;2],
    pub orientation:i8,
    pub native_wire_count:usize,
    pub edges:Vec<EdgeEvidence>,
    pub producer_evidence:String,
}
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EdgeEvidence {
    pub topology_id:u64,
    pub occt_tshape_id:u64,
    pub seam:bool,
    pub degenerated:bool,
    pub same_parameter:bool,
    pub same_range:bool,
    pub pcurves:Vec<PCurve>,
}
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PCurve {
    pub rank:u32,
    pub range:[f64;2],
    pub basis_range:[f64;2],
    pub reversed:bool,
    pub degree:u32,
    pub periodic:bool,
    pub rational:bool,
    pub nurbs_found:bool,
    pub poles:Vec<[f64;2]>,
    pub weights:Vec<f64>,
    pub knots:Vec<f64>,
    pub multiplicities:Vec<i32>,
    pub conic_coefficients:Vec<f64>,
}

use crate::{exchange::{Exchange,FaceKey,LocalSurface},parametric::Patch};
use std::collections::HashSet;
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReviewBatch {
    pub document_key:String,
    pub reviewer:String,
    pub faces:Vec<Review>,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Review {
    pub face:FaceKey,
    pub occt_tshape_id:u64,
    /// Reviewer confirms the native P-curves represent every boundary in a
    /// consistent, unwrapped UV chart and the whole trimmed face lies inside
    /// their common hull, including any internal islands and seam regions.
    pub domain_evidence:String,
    /// Confirms the native frame maps to the solver's right-handed convention
    /// and the supplied orientation is the material-side normal.
    pub frame_evidence:String,
    pub nurbs_normal_derivative_bound:Option<[f64;2]>,
    pub nurbs_regularity_evidence:Option<String>,
    /// Optional reviewed ordered native edge uses, even-odd domain semantics.
    pub linear_trim:Option<LinearTrimReview>,
    /// Optional adaptive curved-boundary review; mutually exclusive with linear_trim.
    pub curved_trim:Option<CurvedTrimReview>,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinearTrimReview {
    pub evidence:String,
    pub wires:Vec<Vec<EdgeUse>>,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CurvedTrimReview {
    pub evidence:String,
    pub wires:Vec<Vec<EdgeUse>>,
    /// Maximum desired radius of each UV boundary enclosure (native units).
    pub target_uv_radius:f64,
    pub max_depth:u8,
}
#[derive(Clone,Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EdgeUse {
    pub topology_id:u64,
    pub rank:u32,
    pub reverse:bool,
}
fn interval(r:[f64;2])->bool{r[0].is_finite()&&r[1].is_finite()&&r[0]<r[1]&&(r[1]-r[0]).is_finite()}
fn nonempty(s:&str)->bool{!s.trim().is_empty()}
impl PCurve {
    /// Positive-weight B-spline control-hull enclosure; no sampled curve.
    /// Full basis hull is used even when the edge only uses a sub-interval.
    pub(crate) fn hull(&self)->Result<[[f64;2];2],String>{
        let n=self.poles.len();let d=self.degree as usize;
        if !self.nurbs_found||!(1..=32).contains(&d)||n<=d||n>4096||
            self.knots.len()!=self.multiplicities.len()||self.knots.len()<2||
            !self.knots.iter().all(|x|x.is_finite())||!self.knots.windows(2).all(|w|w[0]<w[1])||
            !self.multiplicities.iter().all(|m|*m>0&&*m<=d as i32+1)||
            !interval(self.range)||!interval(self.basis_range)||
            self.basis_range[0]!=self.knots[0]||self.basis_range[1]!=self.knots[self.knots.len()-1]||
            self.poles.iter().flatten().any(|x|!x.is_finite())||
            (self.rational&&self.weights.len()!=n)||
            (!self.weights.is_empty()&&(self.weights.len()!=n||self.weights.iter().any(|w|!w.is_finite()||*w<=0.))) {
            return Err("unsupported or inconsistent exact pcurve basis".into())
        }
        let sum=self.multiplicities.iter().map(|m|*m as usize).sum::<usize>();
        if self.periodic {
            // Native compact OCCT periodic curve. Its entire cyclic control
            // hull contains every period; parameter range may cross the seam.
            let seam=self.multiplicities[0] as usize;
            let period=self.knots[self.knots.len()-1]-self.knots[0];
            if seam>d||self.multiplicities.last()!=self.multiplicities.first()||
                self.multiplicities.iter().any(|m|*m as usize>d)||sum!=n+seam||
                !period.is_finite()||period<=0.0||(self.range[1]-self.range[0])>period*64.0{
                return Err("unsupported periodic pcurve convention or span".into())
            }
        }else if sum!=n+d+1||self.multiplicities.first()!=Some(&(d as i32+1))||
            self.multiplicities.last()!=Some(&(d as i32+1))||
            self.range[0]<self.basis_range[0]||self.range[1]>self.basis_range[1] {
            return Err("unsupported nonperiodic pcurve basis".into())
        }
        let mut b=[[f64::INFINITY,f64::NEG_INFINITY];2];
        for pole in &self.poles{for j in 0..2{b[j][0]=b[j][0].min(pole[j]);b[j][1]=b[j][1].max(pole[j]);}}
        Ok(b)
    }
}
impl Candidate {
    fn cover(&self)->Result<[[f64;2];2],String>{
        if self.native_wire_count==0||self.edges.is_empty()||self.edges.len()>4096||
            !interval(self.native_u)||!interval(self.native_v)||!matches!(self.orientation,-1|1)||
            !nonempty(&self.producer_evidence){return Err("incomplete native candidate".into())}
        let mut ids=HashSet::new();let mut occ_ids=HashSet::new();
        let mut b=[[f64::INFINITY,f64::NEG_INFINITY];2];
        for e in &self.edges{
            if !ids.insert(e.topology_id)||!occ_ids.insert(e.occt_tshape_id)||
                e.degenerated||!e.same_parameter||!e.same_range||
                e.pcurves.len()!=(if e.seam{2}else{1}){return Err("unsupported or ambiguous edge evidence".into())}
            let mut ranks=HashSet::new();
            for pc in &e.pcurves{
                if !ranks.insert(pc.rank){return Err("duplicate pcurve rank".into())}
                let a=pc.hull()?;
                for j in 0..2{b[j][0]=b[j][0].min(a[j][0]);b[j][1]=b[j][1].max(a[j][1]);}
            }
        }
        // In addition to the full curve hull retain the producer's native
        // interval hint. Never narrow the covered region using sample points.
        for (j,r) in [self.native_u,self.native_v].into_iter().enumerate(){
            b[j][0]=b[j][0].min(r[0]); b[j][1]=b[j][1].max(r[1]);
        }
        if !b.into_iter().all(interval){return Err("degenerate UV cover".into())}
        Ok(b)
    }
    fn linear_trim(&self,r:&LinearTrimReview)->Result<crate::trim_domain::LinearTrim,String>{
        if !nonempty(&r.evidence)||r.wires.len()!=self.native_wire_count||r.wires.len()>128{
            return Err("linear trim review wire count or evidence invalid".into())
        }
        let mut all=HashSet::new();
        let mut loops=Vec::new();
        for wire in &r.wires{
            if wire.len()<3||wire.len()>4096{return Err("invalid linear wire size".into())}
            let mut vertices=Vec::new();let mut end=None;
            for use_ in wire{
                if !all.insert((use_.topology_id,use_.rank))||all.len()>4096{return Err("duplicate or excessive pcurve uses".into())}
                let e=self.edges.iter().find(|e|e.topology_id==use_.topology_id).ok_or("unknown trim edge")?;
                let pc=e.pcurves.iter().find(|p|p.rank==use_.rank).ok_or("unknown trim pcurve rank")?;
                pc.hull()?;
                if pc.periodic||pc.degree!=1||pc.poles.len()!=2||pc.range!=pc.basis_range||
                    pc.knots.len()!=2||pc.multiplicities.as_slice()!=[2,2] {
                    return Err("linear trim requires exact complete two-pole segments".into())
                }
                let (a,b)=if use_.reverse{(pc.poles[1],pc.poles[0])}else{(pc.poles[0],pc.poles[1])};
                if a==b||end.is_some_and(|p|p!=a){return Err("open or degenerate UV wire".into())}
                vertices.push(a);end=Some(b);
            }
            if end!=vertices.first().copied(){return Err("UV wire does not close exactly".into())}
            if let Surface::Cone{semi_angle,..}=&self.surface{
                for v in &mut vertices{v[1]*=semi_angle.cos();}
            }
            loops.push(vertices);
        }
        if all.len()!=self.edges.iter().map(|e|e.pcurves.len()).sum::<usize>(){return Err("trim review omitted native edge uses".into())}
        Ok(crate::trim_domain::LinearTrim{loops,evidence:r.evidence.clone(),boundary_boxes:vec![]})
    }
    fn reviewed_patch(&self,r:&Review,reviewer:&str)->Result<Patch,String>{
        if !nonempty(&r.domain_evidence)||!nonempty(&r.frame_evidence){return Err("missing domain or frame review evidence".into())}
        let [u,mut v]=self.cover()?;
        let mut surface=self.surface.clone();
        if let Surface::Nurbs{data}=&mut surface{
            data.normal_derivative_bound=r.nurbs_normal_derivative_bound.ok_or("missing NURBS normal derivative bound")?;
            data.regularity_evidence=r.nurbs_regularity_evidence.clone().filter(|s|nonempty(s)).ok_or("missing NURBS regularity evidence")?;
        }else{
            if r.nurbs_normal_derivative_bound.is_some()||r.nurbs_regularity_evidence.is_some(){return Err("unexpected NURBS evidence for analytic support".into())}
            if let Surface::Cone{semi_angle,..}=&surface{
                // OCCT conic V is slant distance; solver V is axial distance.
                v=v.map(|x|x*semi_angle.cos());
            }
        }
        let trim_domain=match (&r.linear_trim,&r.curved_trim){
            (Some(l),None)=>Some(self.linear_trim(l)?),
            (None,Some(c))=>Some(crate::curved_trim::build(self,c)?),
            (None,None)=>None,
            _=>return Err("choose either linear or curved trim review".into()),
        };
        let patch=Patch{surface,u,v,orientation:self.orientation,trim_domain,
            trim_evidence:format!("reviewed conservative UV cover (not exact trim); reviewer={reviewer}; native={}; domain={}; frame={}",self.producer_evidence,r.domain_evidence,r.frame_evidence)};
        patch.validate().map_err(|e|format!("unsupported cover: {e:?}"))?;
        Ok(patch)
    }
}
/// All-or-nothing promotion; preserve every unreviewed candidate and existing
/// plane/cylinder record. Binding is by revision, occurrence, source face and
/// mapped native face. No approval is generated from an AI confidence score.
pub fn approve(exchange:&Exchange,batch:&ReviewBatch)->Result<Exchange,String>{
    exchange.validate().map_err(|e|format!("{e:?}"))?;
    if exchange.document_key!=batch.document_key||!nonempty(&batch.reviewer)||batch.faces.is_empty()||batch.faces.len()>4096{
        return Err("review revision, reviewer or batch size invalid".into())
    }
    let mut out=exchange.clone();
    let mut reviewed=HashSet::new();
    for r in &batch.faces{
        if !reviewed.insert(&r.face){return Err("duplicate face review".into())}
        let occ=out.occurrences.iter_mut().find(|o|o.occurrence_key==r.face.occurrence_key&&o.geometry_id==r.face.geometry_id)
            .ok_or("review occurrence missing")?;
        if !occ.exact_solid||!occ.complete_topology{return Err("review occurrence lacks exact topology".into())}
        let f=occ.faces.iter_mut().find(|f|f.topology_id==r.face.topology_id&&f.occt_tshape_id==r.occt_tshape_id)
            .ok_or("review face or native identity mismatch")?;
        let LocalSurface::ParametricCandidate{candidate}=&f.surface else{return Err("review target is not a native candidate".into())};
        let patch=candidate.reviewed_patch(r,&batch.reviewer)?;
        f.surface=LocalSurface::Parametric{patch};
    }
    out.diagnostics.push(format!("{} native face candidates promoted to reviewed UV covers by {}",reviewed.len(),batch.reviewer));
    out.validate().map_err(|e|format!("{e:?}"))?;
    Ok(out)
}
