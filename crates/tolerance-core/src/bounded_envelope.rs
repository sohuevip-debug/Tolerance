//! Bounded linear feasibility and projection enclosure. Floating point interval
//! arithmetic expands each elementary operation. No claim about nonlinear
//! mates or full B-Rep interference is made by this module.
use serde::{Deserialize,Serialize};

#[derive(Clone,Copy,Debug,Deserialize,Serialize)]
pub struct Interval(pub f64,pub f64);
impl Interval {
    fn valid(self)->bool{self.0.is_finite()&&self.1.is_finite()&&self.0<=self.1}
    fn intersect(self,b:Self)->Option<Self>{let x=Self(self.0.max(b.0),self.1.min(b.1));(x.0<=x.1).then_some(x)}
    fn width(self)->f64{self.1-self.0}
    fn midpoint(self)->f64{self.0*0.5+self.1*0.5}
    fn contains(self,b:Self)->bool{self.0<=b.0&&b.1<=self.1}
    fn hull(self,b:Self)->Self{Self(self.0.min(b.0),self.1.max(b.1))}
}
fn down(x:f64)->f64{
    if !x.is_finite(){return x}if x==0.{return -f64::from_bits(1)}
    f64::from_bits(if x>0.{x.to_bits()-1}else{x.to_bits()+1})
}
fn up(x:f64)->f64{
    if !x.is_finite(){return x}if x==0.{return f64::from_bits(1)}
    f64::from_bits(if x>0.{x.to_bits()+1}else{x.to_bits()-1})
}
fn add(a:Interval,b:Interval)->Interval{Interval(down(a.0+b.0),up(a.1+b.1))}
fn subtract(a:Interval,b:Interval)->Interval{Interval(down(a.0-b.1),up(a.1-b.0))}
fn scale(a:Interval,c:f64)->Interval{
    if c==0.{return Interval(0.,0.)}
    let (l,h)=if c>0.{(a.0*c,a.1*c)}else{(a.1*c,a.0*c)};Interval(down(l),up(h))
}
fn divide(a:Interval,c:f64)->Interval{
    let (l,h)=if c>0.{(a.0/c,a.1/c)}else{(a.1/c,a.0/c)};Interval(down(l),up(h))
}
fn projection(row:&[f64],bounds:&[Interval],offset:f64)->Interval{
    let mut v=Interval(offset,offset);
    for (&c,&b) in row.iter().zip(bounds){if c!=0.{v=add(v,scale(b,c));}}v
}
/// Outward enclosure of an affine quantity on an explicit finite box.
pub fn affine_interval(q:&Affine,b:&[Interval])->Result<Interval,String>{
    if q.coefficients.len()!=b.len()||!q.nominal.is_finite()||q.coefficients.iter().any(|x|!x.is_finite())||b.iter().any(|x|!x.valid()){
        return Err("invalid affine interval input".into())
    }
    let v=projection(&q.coefficients,b,q.nominal);if !v.valid(){return Err("affine interval overflow".into())}Ok(v)
}
#[derive(Clone,Debug)]
pub struct Constraint{pub coefficients:Vec<f64>,pub allowed:Interval}
#[derive(Clone,Debug)]
pub struct Probe{pub coefficients:Vec<f64>,pub nominal:f64,pub limits:Interval}
#[derive(Clone,Debug)]
pub struct Affine{pub coefficients:Vec<f64>,pub nominal:f64}
/// Two stations, each with two perpendicular radial components. The
/// maximum station norm bounds the full affine axis segment.
#[derive(Clone,Debug)]
pub struct AxisZone{pub stations:[[Affine;2];2],pub diameter_limit_mm:f64,pub material:Option<AxisMaterial>,pub gauge:Option<AxisGauge>}
/// Ideal transverse cylindrical gauge over the reviewed axis segment.
#[derive(Clone,Debug)]
pub struct AxisGauge{pub diameter_mm:f64,pub internal_target:bool}
#[derive(Debug,Serialize)]
pub struct GaugeOutput{
    pub gauge_diameter_mm:f64,pub internal_target:bool,pub outer_radial_clearance_mm:Option<Interval>,
    pub outer_clearance_nonnegative:Option<bool>,pub passing_witness:Option<Vec<f64>>,pub passing_witness_clearance_mm:Option<Interval>,
    pub interference_witness:Option<Vec<f64>>,pub interference_witness_clearance_mm:Option<Interval>,
    pub status:&'static str,
}
/// Affine feature diameter and explicit material-condition allowance policy.
#[derive(Clone,Debug)]
pub struct AxisMaterial{pub size:Affine,pub size_limits_mm:Interval,pub bonus_from_lower:bool}
#[derive(Debug,Serialize)]
pub struct MaterialOutput{
    pub size_limits_mm:Interval,pub bonus_from_lower:bool,
    pub outer_size_mm:Option<Interval>,pub outer_bonus_mm:Option<Interval>,pub outer_margin_mm:Option<Interval>,
    pub outer_joint_within_limits:Option<bool>,pub witnessed_size_violation:bool,pub witnessed_zone_violation:bool,
    pub size_violation_witness:Option<Vec<f64>>,pub strongest_margin_witness_mm:Option<Interval>,
    pub strongest_margin_witness:Option<Vec<f64>>,pub strongest_margin_witness_size_mm:Option<Interval>,
    pub strongest_margin_witness_bonus_mm:Option<Interval>,pub strongest_margin_witness_diameter_mm:Option<Interval>,
}
/// Pairwise projected height differences of a finite vertex set. A floating
/// oriented slab needs max |height_i-height_j|, not a fixed center.
#[derive(Clone,Debug)]
pub struct SlabZone{pub differences:Vec<Affine>,pub width_limit_mm:f64}
#[derive(Debug,Serialize)]
pub struct SlabOutput{
    pub width_limit_mm:f64,pub outer_width_mm:Option<Interval>,
    pub strongest_witness_width_mm:Option<Interval>,pub strongest_witness:Option<Vec<f64>>,
    pub governing_pair_index:Option<usize>,pub outer_bounds_within_limit:Option<bool>,pub witnessed_violation:bool,
}
#[derive(Debug,Serialize)]
pub struct ZoneOutput{
    pub diameter_limit_mm:f64,pub outer_diameter_mm:Option<Interval>,
    pub strongest_witness_diameter_mm:Option<Interval>,
    pub strongest_witness:Option<Vec<f64>>,
    pub outer_bounds_within_limit:Option<bool>,pub witnessed_violation:bool,pub material:Option<MaterialOutput>,pub gauge:Option<GaugeOutput>,
}
/// All referenced axis zones must pass on the same joint vector.
#[derive(Clone,Debug)]
pub struct AxisGroup{pub axis_indices:Vec<usize>,pub gauge_only:bool}
#[derive(Debug,Serialize)]
pub struct GroupOutput{
    pub axis_indices:Vec<usize>,pub gauge_only:bool,pub outer_max_excess_mm:Option<Interval>,
    pub excluded_boxes:usize,pub included_boxes:usize,pub unresolved_boxes:usize,
    pub joint_pass_witness:Option<Vec<f64>>,pub joint_pass_witness_excess_mm:Option<Interval>,
    pub joint_fail_witness:Option<Vec<f64>>,pub joint_fail_witness_excess_mm:Option<Interval>,
    pub status:&'static str,
}
#[derive(Clone,Copy,Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{pub max_nodes:usize,pub max_depth:usize,pub contraction_passes:usize,pub relative_box_width:f64}
#[derive(Debug,Serialize)]
pub struct Output{
    pub nominal_mm:f64,pub outer_bounds_mm:Option<Interval>,
    /// Enclosure of individually feasible numerical midpoint and feasible-box corner witnesses.
    pub witnessed_values_mm:Option<Interval>,pub observed_min_witness:Option<Vec<f64>>,pub observed_max_witness:Option<Vec<f64>>,pub limits_mm:Interval,
    pub outer_bounds_within_limits:Option<bool>,pub witnessed_violation:bool,
}
/// Explicit selected acceptance constraints. All selected outputs must pass
/// at the same vector, in addition to the existing assembly boundaries.
#[derive(Clone,Debug,Default,Serialize)]
pub struct Acceptance{
    pub probes:Vec<usize>,pub axes:Vec<usize>,pub slabs:Vec<usize>,pub groups:Vec<usize>,pub gauges:Vec<usize>,
}
impl Acceptance{
    fn is_empty(&self)->bool{self.probes.is_empty()&&self.axes.is_empty()&&self.slabs.is_empty()&&self.groups.is_empty()&&self.gauges.is_empty()}
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub visited_nodes:usize,pub discarded_infeasible_boxes:usize,pub retained_boxes:usize,
    pub fully_feasible_boxes:usize,pub feasible_midpoints:usize,pub budget_exhausted:bool,
    pub first_witness:Option<Vec<f64>>,pub status:&'static str,pub outputs:Vec<Output>,pub axis_zones:Vec<ZoneOutput>,pub slab_zones:Vec<SlabOutput>,pub axis_groups:Vec<GroupOutput>,pub required_gauge_indices:Vec<usize>,pub boundary_excluded_boxes:usize,pub boundary_unresolved_retained_boxes:usize,
    #[serde(skip_serializing_if="Option::is_none")]pub acceptance:Option<Acceptance>,
    pub acceptance_excluded_boxes:usize,pub acceptance_unresolved_retained_boxes:usize,
}
fn record_witness(q:&Probe,o:&mut Output,values:&[f64])->Result<(),String>{
    let points:Vec<_>=values.iter().map(|&x|Interval(x,x)).collect();
    let v=projection(&q.coefficients,&points,q.nominal);
    if !v.valid(){return Err("witness projection overflow".into())}
    if o.witnessed_values_mm.map_or(true,|old|v.0<old.0){o.observed_min_witness=Some(values.to_vec());}
    if o.witnessed_values_mm.map_or(true,|old|v.1>old.1){o.observed_max_witness=Some(values.to_vec());}
    o.witnessed_values_mm=Some(o.witnessed_values_mm.map_or(v,|old|old.hull(v)));
    if v.intersect(q.limits).is_none(){o.witnessed_violation=true}
    Ok(())
}
fn squared(v:Interval)->Interval{
    let low=if v.0<=0.&&v.1>=0.{0.}else{v.0.abs().min(v.1.abs())};
    let high=v.0.abs().max(v.1.abs());
    Interval(down(low*low).max(0.),up(high*high))
}
fn diameter(q:&AxisZone,b:&[Interval])->Result<Interval,String>{
    let mut d=Interval(0.,0.);
    for station in &q.stations{
        let radial=station.each_ref().map(|c|projection(&c.coefficients,b,c.nominal));
        if radial.iter().any(|x|!x.valid()){return Err("axis zone projection overflow".into())}
        let sum=add(squared(radial[0]),squared(radial[1]));
        let r=Interval(down(2.*down(sum.0.max(0.).sqrt())).max(0.),up(2.*up(sum.1.sqrt())));
        if !r.valid(){return Err("axis zone diameter overflow".into())}
        d=Interval(d.0.max(r.0),d.1.max(r.1));
    }Ok(d)
}
fn material_projection(q:&AxisZone,m:&AxisMaterial,b:&[Interval],diameter:Interval)->Result<(Interval,Interval,Interval),String>{
    let size=projection(&m.size.coefficients,b,m.size.nominal);
    if !size.valid(){return Err("material size projection overflow".into())}
    // Clamp only the bonus evaluation to the drawing size limits. Size
    // itself is checked independently and is never clamped for acceptance.
    let lo=m.size_limits_mm.0;let hi=m.size_limits_mm.1;
    let clamped=Interval(size.0.clamp(lo,hi),size.1.clamp(lo,hi));
    let raw=if m.bonus_from_lower{subtract(clamped,Interval(lo,lo))}else{subtract(Interval(hi,hi),clamped)};
    let bonus=Interval(raw.0.max(0.),raw.1.max(0.));
    let margin=subtract(subtract(diameter,Interval(q.diameter_limit_mm,q.diameter_limit_mm)),bonus);
    if !bonus.valid()||!margin.valid(){return Err("material allowance arithmetic overflow".into())}
    Ok((size,bonus,margin))
}
fn material_witness(q:&AxisZone,m:&AxisMaterial,o:&mut MaterialOutput,points:&[Interval],values:&[f64],diameter:Interval)->Result<(),String>{
    let (size,bonus,margin)=material_projection(q,m,points,diameter)?;
    if size.intersect(m.size_limits_mm).is_none(){
        o.witnessed_size_violation=true;if o.size_violation_witness.is_none(){o.size_violation_witness=Some(values.to_vec());}
    }
    // Margin uses a clamped nonnegative allowance, even when sizes are
    // outside their limits; an invalid size never becomes a joint pass.
    if margin.0>0.{o.witnessed_zone_violation=true;}
    if o.strongest_margin_witness_mm.map_or(true,|old|margin.0>old.0){
        o.strongest_margin_witness_mm=Some(margin);o.strongest_margin_witness=Some(values.to_vec());
        o.strongest_margin_witness_size_mm=Some(size);o.strongest_margin_witness_bonus_mm=Some(bonus);o.strongest_margin_witness_diameter_mm=Some(diameter);
    }
    Ok(())
}
fn gauge_clearance(q:&AxisZone,g:&AxisGauge,b:&[Interval],dia:Interval)->Result<Interval,String>{
    let m=q.material.as_ref().ok_or("gauge requires explicit affine size model")?;
    let size=projection(&m.size.coefficients,b,m.size.nominal);
    if !size.valid(){return Err("gauge size projection overflow".into())}
    let gauge=Interval(g.diameter_mm,g.diameter_mm);
    let diameter_gap=if g.internal_target{subtract(size,gauge)}else{subtract(gauge,size)};
    let c=scale(subtract(diameter_gap,dia),0.5);
    if !c.valid(){return Err("gauge radial clearance overflow".into())}Ok(c)
}
fn gauge_witness(q:&AxisZone,g:&AxisGauge,o:&mut GaugeOutput,points:&[Interval],values:&[f64],diameter:Interval)->Result<(),String>{
    let c=gauge_clearance(q,g,points,diameter)?;
    let m=q.material.as_ref().ok_or("gauge size model unavailable")?;
    let size=projection(&m.size.coefficients,points,m.size.nominal);
    // Physical diameter must be positive; design-size acceptance is
    // tracked separately by the material result.
    if size.0<=0.{return Ok(())}
    if c.0>=0.&&o.passing_witness_clearance_mm.map_or(true,|old|c.0>old.0){
        o.passing_witness=Some(values.to_vec());o.passing_witness_clearance_mm=Some(c);
    }
    if c.1<0.&&o.interference_witness_clearance_mm.map_or(true,|old|c.1<old.1){
        o.interference_witness=Some(values.to_vec());o.interference_witness_clearance_mm=Some(c);
    }Ok(())
}
fn zone_witness(q:&AxisZone,o:&mut ZoneOutput,values:&[f64])->Result<(),String>{
    let points:Vec<_>=values.iter().map(|&x|Interval(x,x)).collect();
    let v=diameter(q,&points)?;
    if o.strongest_witness_diameter_mm.map_or(true,|old|v.0>old.0){
        o.strongest_witness_diameter_mm=Some(v);o.strongest_witness=Some(values.to_vec());
    }
    if v.0>q.diameter_limit_mm{o.witnessed_violation=true}
    if let (Some(m),Some(out))=(&q.material,&mut o.material){material_witness(q,m,out,&points,values,v)?;}
    if let (Some(g),Some(out))=(&q.gauge,&mut o.gauge){gauge_witness(q,g,out,&points,values,v)?;}
    Ok(())
}
fn slab_width(q:&SlabZone,b:&[Interval])->Result<(Interval,usize,f64),String>{
    let mut width=Interval(0.,0.);let mut governing=0;let mut sign=1.;
    for (i,c) in q.differences.iter().enumerate(){
        let v=projection(&c.coefficients,b,c.nominal);
        if !v.valid(){return Err("slab projection overflow".into())}
        let lo=if v.0<=0.&&v.1>=0.{0.}else{v.0.abs().min(v.1.abs())};
        let hi=v.0.abs().max(v.1.abs());
        if hi>width.1{governing=i;sign=if v.0.abs()>v.1.abs(){-1.}else{1.};}
        width=Interval(width.0.max(lo),width.1.max(hi));
    }Ok((width,governing,sign))
}
fn slab_witness(q:&SlabZone,o:&mut SlabOutput,values:&[f64])->Result<(),String>{
    let points:Vec<_>=values.iter().map(|&x|Interval(x,x)).collect();
    let (v,_,_)=slab_width(q,&points)?;
    // Governing witness pair is selected by the strongest certified lower
    // bound, not by an unrelated upper interval extreme.
    if o.strongest_witness_width_mm.map_or(true,|old|v.0>old.0){
        let mut best=0.;let mut index=0;
        for (i,c) in q.differences.iter().enumerate(){
            let d=projection(&c.coefficients,&points,c.nominal);
            let lo=if d.0<=0.&&d.1>=0.{0.}else{d.0.abs().min(d.1.abs())};
            if lo>best{best=lo;index=i;}
        }
        o.strongest_witness_width_mm=Some(v);o.strongest_witness=Some(values.to_vec());o.governing_pair_index=Some(index);
    }
    if v.0>q.width_limit_mm{o.witnessed_violation=true}
    Ok(())
}
fn axis_excess(z:&AxisZone,gauge_only:bool,b:&[Interval])->Result<Interval,String>{
    let dia=diameter(z,b)?;
    let mut v=subtract(dia,Interval(z.diameter_limit_mm,z.diameter_limit_mm));
    if gauge_only{
        let g=z.gauge.as_ref().ok_or("gauge group requires a gauge each member")?;
        let m=z.material.as_ref().ok_or("gauge group requires physical size model")?;
        let size=projection(&m.size.coefficients,b,m.size.nominal);
        let clearance=gauge_clearance(z,g,b,dia)?;
        let excess=scale(clearance,-2.);
        let physical=subtract(Interval(1e-12,1e-12),size);
        v=Interval(excess.0.max(physical.0),excess.1.max(physical.1));
    }else if let Some(m)=&z.material{
        let (size,_,margin)=material_projection(z,m,b,dia)?;
        let low=subtract(Interval(m.size_limits_mm.0,m.size_limits_mm.0),size);
        let high=subtract(size,Interval(m.size_limits_mm.1,m.size_limits_mm.1));
        v=Interval(margin.0.max(low.0).max(high.0),margin.1.max(low.1).max(high.1));
    }
    if !v.valid(){return Err("joint axis projection overflow".into())}Ok(v)
}
fn group_excess(q:&AxisGroup,zones:&[AxisZone],b:&[Interval])->Result<Interval,String>{
    let mut result:Option<Interval>=None;
    for &i in &q.axis_indices{
        let v=axis_excess(&zones[i],q.gauge_only,b)?;
        result=Some(result.map_or(v,|old|Interval(old.0.max(v.0),old.1.max(v.1))));
    }result.ok_or_else(||"empty axis group".into())
}
fn group_witness(q:&AxisGroup,o:&mut GroupOutput,zones:&[AxisZone],points:&[Interval],values:&[f64])->Result<(),String>{
    let v=group_excess(q,zones,points)?;
    if v.1<=0.&&o.joint_pass_witness_excess_mm.map_or(true,|old|v.1<old.1){
        o.joint_pass_witness=Some(values.to_vec());o.joint_pass_witness_excess_mm=Some(v);
    }
    if v.0>0.&&o.joint_fail_witness_excess_mm.map_or(true,|old|v.0>old.0){
        o.joint_fail_witness=Some(values.to_vec());o.joint_fail_witness_excess_mm=Some(v);
    }Ok(())
}
/// Interval contraction of A*x in [lo,hi]. Prefix/suffix sums use the old
/// box for that row; narrowing any coordinate cannot invalidate the others.
fn contract(box_:&mut [Interval],rows:&[Constraint],passes:usize)->Result<bool,String>{
    let n=box_.len();
    for _ in 0..passes{
        for row in rows{
            let mut prefix=vec![Interval(0.,0.);n+1];let mut suffix=prefix.clone();
            for j in 0..n{prefix[j+1]=if row.coefficients[j]==0.{prefix[j]}else{add(prefix[j],scale(box_[j],row.coefficients[j]))};}
            if !prefix[n].valid(){return Err("linear interval arithmetic overflow".into())}
            if prefix[n].intersect(row.allowed).is_none(){return Ok(false)}
            for j in (0..n).rev(){suffix[j]=if row.coefficients[j]==0.{suffix[j+1]}else{add(suffix[j+1],scale(box_[j],row.coefficients[j]))};}
            for j in 0..n{
                let c=row.coefficients[j];if c==0.{continue}
                let rest=add(prefix[j],suffix[j+1]);
                let rhs=subtract(row.allowed,rest);
                let bound=divide(rhs,c);
                // Overflow cannot be used to discard feasible points.
                if bound.0.is_nan()||bound.1.is_nan(){return Err("linear contraction arithmetic overflow".into())}
                let Some(overlap)=box_[j].intersect(bound)else{return Ok(false)};
                box_[j]=overlap;
            }
        }
    }
    Ok(true)
}
pub fn evaluate(bounds:&[Interval],rows:&[Constraint],probes:&[Probe],p:Policy)->Result<Report,String>{
    evaluate_with_zones(bounds,rows,probes,&[],p)
}
pub fn evaluate_with_zones(bounds:&[Interval],rows:&[Constraint],probes:&[Probe],zones:&[AxisZone],p:Policy)->Result<Report,String>{
    evaluate_with_geometric_zones(bounds,rows,probes,zones,&[],p)
}
pub fn evaluate_with_geometric_zones(bounds:&[Interval],rows:&[Constraint],probes:&[Probe],zones:&[AxisZone],slabs:&[SlabZone],p:Policy)->Result<Report,String>{
    evaluate_with_axis_groups(bounds,rows,probes,zones,slabs,&[],p)
}
pub fn evaluate_with_axis_groups(bounds:&[Interval],rows:&[Constraint],probes:&[Probe],zones:&[AxisZone],slabs:&[SlabZone],groups:&[AxisGroup],p:Policy)->Result<Report,String>{
    evaluate_with_boundaries(bounds,rows,probes,zones,slabs,groups,&[],p)
}
// Return (excluded, completely included) for an ideal radial boundary.
fn boundary_state(zones:&[AxisZone],indices:&[usize],b:&[Interval])->Result<(bool,bool),String>{
    let mut full=true;
    for &i in indices{
        let z=&zones[i];let g=z.gauge.as_ref().ok_or("missing required gauge")?;
        let m=z.material.as_ref().ok_or("missing boundary size model")?;
        let size=projection(&m.size.coefficients,b,m.size.nominal);
        let c=gauge_clearance(z,g,b,diameter(z,b)?)?;
        if size.1<=0.||c.1<0.{return Ok((true,false))}
        full&=size.0>0.&&c.0>=0.;
    }Ok((false,full))
}
fn acceptance_state(a:&Acceptance,probes:&[Probe],zones:&[AxisZone],slabs:&[SlabZone],groups:&[AxisGroup],b:&[Interval])->Result<(bool,bool),String>{
    let mut full=true;
    for &i in &a.probes{
        let q=&probes[i];let v=projection(&q.coefficients,b,q.nominal);
        if !v.valid(){return Err("joint probe projection overflow".into())}
        if v.intersect(q.limits).is_none(){return Ok((true,false))}
        full&=q.limits.contains(v);
    }
    for &i in &a.axes{
        let v=axis_excess(&zones[i],false,b)?;
        if v.0>0.{return Ok((true,false))}full&=v.1<=0.;
    }
    for &i in &a.slabs{
        let q=&slabs[i];let (v,_,_)=slab_width(q,b)?;
        if v.0>q.width_limit_mm{return Ok((true,false))}full&=v.1<=q.width_limit_mm;
    }
    for &i in &a.groups{
        let v=group_excess(&groups[i],zones,b)?;
        if v.0>0.{return Ok((true,false))}full&=v.1<=0.;
    }
    let (excluded,gauge_full)=boundary_state(zones,&a.gauges,b)?;
    Ok((excluded,full&&gauge_full))
}
pub fn evaluate_with_boundaries(bounds:&[Interval],rows:&[Constraint],probes:&[Probe],zones:&[AxisZone],slabs:&[SlabZone],groups:&[AxisGroup],required_gauges:&[usize],p:Policy)->Result<Report,String>{
    evaluate_with_acceptance(bounds,rows,probes,zones,slabs,groups,required_gauges,&Acceptance::default(),p)
}
/// The same interval search, with an explicit common-vector acceptance filter.
/// Retained boxes enclose the selected feasible set; absence of a witness
/// alone is unknown, and only elimination of every box proves infeasibility
/// within the supplied numerical linear model.
fn validate_bounded_inputs(bounds:&[Interval],rows:&[Constraint],probes:&[Probe],zones:&[AxisZone],slabs:&[SlabZone],groups:&[AxisGroup],required_gauges:&[usize],acceptance:&Acceptance,p:Policy)->Result<(),String>{
    if required_gauges.len()>12||required_gauges.iter().any(|&i|zones.get(i).is_none_or(|z|z.gauge.is_none()||z.material.is_none()))||
        required_gauges.iter().collect::<std::collections::BTreeSet<_>>().len()!=required_gauges.len(){return Err("invalid required datum boundary indices".into())}
    let n=bounds.len();let m=rows.len();let k=probes.len();let z=zones.len();let f=slabs.len();
    let group_members=groups.iter().fold(0usize,|a,g|a.saturating_add(g.axis_indices.len()));
    if groups.len()>8||group_members>64||groups.iter().any(|g|g.axis_indices.len()<2||g.axis_indices.iter().any(|&i|i>=z||g.gauge_only&&zones[i].gauge.is_none())||g.axis_indices.iter().collect::<std::collections::BTreeSet<_>>().len()!=g.axis_indices.len()){return Err("invalid joint axis group indices or budget".into())}
    let valid_indices=|ids:&[usize],n:usize|ids.iter().all(|&i|i<n)&&ids.iter().collect::<std::collections::BTreeSet<_>>().len()==ids.len();
    if !valid_indices(&acceptance.probes,k)||!valid_indices(&acceptance.axes,z)||!valid_indices(&acceptance.slabs,f)||
        !valid_indices(&acceptance.groups,groups.len())||!valid_indices(&acceptance.gauges,z)||
        acceptance.gauges.iter().any(|&i|zones[i].gauge.is_none()||zones[i].material.is_none()){
        return Err("invalid common-vector acceptance indices".into())
    }
    let extra=3*acceptance.probes.len()+90*acceptance.axes.len()+
        8*acceptance.slabs.iter().map(|&i|slabs[i].differences.len()).sum::<usize>()+
        90*acceptance.groups.iter().map(|&i|groups[i].axis_indices.len()).sum::<usize>()+24*acceptance.gauges.len();
    let pairs=slabs.iter().fold(0usize,|a,q|a.saturating_add(q.differences.len()));
    if n>192||m>256||(k+z+f==0&&m==0)||k+4*z>64||z>16||f>16||pairs>4096||p.max_nodes==0||p.max_nodes>8192||p.max_depth==0||p.max_depth>64||
        p.contraction_passes==0||p.contraction_passes>8||!p.relative_box_width.is_finite()||
        p.relative_box_width<=0.||p.relative_box_width>1.||
        p.max_nodes.saturating_mul(n.max(1)).saturating_mul(m.max(1).saturating_mul(p.contraction_passes).saturating_add(3*k+90*z).saturating_add(8*pairs).saturating_add(24*group_members).saturating_add(24*required_gauges.len()).saturating_add(extra))>30_000_000{
        return Err("invalid envelope search policy or arithmetic budget exceeded".into())
    }
    let input_interval=|v:Interval|v.valid()&&v.0.abs().max(v.1.abs())<=1e12;
    let coefficients=|v:&[f64]|v.len()==n&&v.iter().all(|x|x.is_finite()&&x.abs()<=1e12);
    if bounds.iter().any(|&b|!input_interval(b))||rows.iter().any(|r|!input_interval(r.allowed)||!coefficients(&r.coefficients))||
        probes.iter().any(|q|!input_interval(q.limits)||!q.nominal.is_finite()||q.nominal.abs()>1e12||!coefficients(&q.coefficients))||
        zones.iter().any(|q|!q.diameter_limit_mm.is_finite()||q.diameter_limit_mm<0.||q.diameter_limit_mm>1e12||q.stations.iter().flatten().any(|c|!c.nominal.is_finite()||c.nominal.abs()>1e12||!coefficients(&c.coefficients))||
            q.material.as_ref().is_some_and(|m|!input_interval(m.size_limits_mm)||m.size_limits_mm.0<=0.||
                !m.size.nominal.is_finite()||m.size.nominal<=0.||m.size.nominal>1e12||!coefficients(&m.size.coefficients))||q.gauge.as_ref().is_some_and(|g|q.material.is_none()||!g.diameter_mm.is_finite()||g.diameter_mm<=0.||g.diameter_mm>1e12))||
        slabs.iter().any(|q|!q.width_limit_mm.is_finite()||q.width_limit_mm<0.||q.width_limit_mm>1e12||q.differences.is_empty()||q.differences.iter().any(|c|!c.nominal.is_finite()||c.nominal.abs()>1e12||!coefficients(&c.coefficients))){
        return Err("invalid bounded linear model".into())
    }
    Ok(())
}

/// Sufficient enclosure of every point of the *original*, uncontracted box.
/// False means proof not obtained, never that a feasible point is absent.
#[derive(Debug,Serialize)]
pub struct BoxCertificate{
    pub noncontained_row_indices:Vec<usize>,pub required_boundaries_enclosed:bool,
    pub selected_acceptance_enclosed:bool,pub fully_enclosed:bool,
}
pub fn certify_uncontracted_box(bounds:&[Interval],rows:&[Constraint],probes:&[Probe],zones:&[AxisZone],slabs:&[SlabZone],groups:&[AxisGroup],required_gauges:&[usize],acceptance:&Acceptance)->Result<BoxCertificate,String>{
    let p=Policy{max_nodes:1,max_depth:1,contraction_passes:1,relative_box_width:1.0};
    validate_bounded_inputs(bounds,rows,probes,zones,slabs,groups,required_gauges,acceptance,p)?;
    let mut failed=Vec::new();
    for (i,r) in rows.iter().enumerate(){
        let v=projection(&r.coefficients,bounds,0.0);
        if !v.valid(){return Err("uncontracted row projection overflow".into())}
        if !r.allowed.contains(v){failed.push(i);}
    }
    let required=boundary_state(zones,required_gauges,bounds)?.1;
    let selected=acceptance_state(acceptance,probes,zones,slabs,groups,bounds)?.1;
    Ok(BoxCertificate{fully_enclosed:failed.is_empty()&&required&&selected,noncontained_row_indices:failed,
        required_boundaries_enclosed:required,selected_acceptance_enclosed:selected})
}

pub fn evaluate_with_acceptance(bounds:&[Interval],rows:&[Constraint],probes:&[Probe],zones:&[AxisZone],slabs:&[SlabZone],groups:&[AxisGroup],required_gauges:&[usize],acceptance:&Acceptance,p:Policy)->Result<Report,String>{
    validate_bounded_inputs(bounds,rows,probes,zones,slabs,groups,required_gauges,acceptance,p)?;
    let n=bounds.len();
    let original_width:Vec<_>=bounds.iter().map(|x|x.width()).collect();
    let mut pending=vec![(bounds.to_vec(),0usize)];
    let mut report=Report{visited_nodes:0,discarded_infeasible_boxes:0,retained_boxes:0,fully_feasible_boxes:0,
        feasible_midpoints:0,budget_exhausted:false,first_witness:None,status:"unresolved",outputs:probes.iter().map(|q|Output{
            nominal_mm:q.nominal,outer_bounds_mm:None,witnessed_values_mm:None,observed_min_witness:None,observed_max_witness:None,limits_mm:q.limits,outer_bounds_within_limits:None,witnessed_violation:false}).collect(),axis_zones:zones.iter().map(|q|ZoneOutput{diameter_limit_mm:q.diameter_limit_mm,outer_diameter_mm:None,strongest_witness_diameter_mm:None,strongest_witness:None,outer_bounds_within_limit:None,witnessed_violation:false,material:q.material.as_ref().map(|m|MaterialOutput{
            size_limits_mm:m.size_limits_mm,bonus_from_lower:m.bonus_from_lower,outer_size_mm:None,outer_bonus_mm:None,outer_margin_mm:None,
            outer_joint_within_limits:None,witnessed_size_violation:false,witnessed_zone_violation:false,size_violation_witness:None,
            strongest_margin_witness_mm:None,strongest_margin_witness:None,strongest_margin_witness_size_mm:None,strongest_margin_witness_bonus_mm:None,strongest_margin_witness_diameter_mm:None}),gauge:q.gauge.as_ref().map(|g|GaugeOutput{gauge_diameter_mm:g.diameter_mm,internal_target:g.internal_target,outer_radial_clearance_mm:None,outer_clearance_nonnegative:None,passing_witness:None,passing_witness_clearance_mm:None,interference_witness:None,interference_witness_clearance_mm:None,status:"unresolved"})}).collect(),slab_zones:slabs.iter().map(|q|SlabOutput{width_limit_mm:q.width_limit_mm,outer_width_mm:None,strongest_witness_width_mm:None,strongest_witness:None,governing_pair_index:None,outer_bounds_within_limit:None,witnessed_violation:false}).collect(),axis_groups:groups.iter().map(|g|GroupOutput{axis_indices:g.axis_indices.clone(),gauge_only:g.gauge_only,outer_max_excess_mm:None,excluded_boxes:0,included_boxes:0,unresolved_boxes:0,joint_pass_witness:None,joint_pass_witness_excess_mm:None,joint_fail_witness:None,joint_fail_witness_excess_mm:None,status:"unresolved"}).collect(),required_gauge_indices:required_gauges.to_vec(),boundary_excluded_boxes:0,boundary_unresolved_retained_boxes:0,acceptance:(!acceptance.is_empty()).then(||acceptance.clone()),acceptance_excluded_boxes:0,acceptance_unresolved_retained_boxes:0};
    let retain=|b:&[Interval],r:&mut Report|->Result<(),String>{
        let (excluded,full)=boundary_state(zones,required_gauges,b)?;
        if excluded{r.boundary_excluded_boxes+=1;r.discarded_infeasible_boxes+=1;return Ok(())}
        let (accept_excluded,accept_full)=acceptance_state(acceptance,probes,zones,slabs,groups,b)?;
        if accept_excluded{r.acceptance_excluded_boxes+=1;r.discarded_infeasible_boxes+=1;return Ok(())}
        if !full{r.boundary_unresolved_retained_boxes+=1;}
        if !accept_full{r.acceptance_unresolved_retained_boxes+=1;}
        r.retained_boxes+=1;
        for (q,o) in probes.iter().zip(&mut r.outputs){
            let v=projection(&q.coefficients,b,q.nominal);
            if !v.valid(){return Err("projection overflow".into())}
            o.outer_bounds_mm=Some(o.outer_bounds_mm.map_or(v,|old|old.hull(v)));
        }
        for (q,o) in zones.iter().zip(&mut r.axis_zones){
            let v=diameter(q,b)?;o.outer_diameter_mm=Some(o.outer_diameter_mm.map_or(v,|old|old.hull(v)));
            if let (Some(m),Some(out))=(&q.material,&mut o.material){
                let (size,bonus,margin)=material_projection(q,m,b,v)?;
                out.outer_size_mm=Some(out.outer_size_mm.map_or(size,|old|old.hull(size)));
                out.outer_bonus_mm=Some(out.outer_bonus_mm.map_or(bonus,|old|old.hull(bonus)));
                out.outer_margin_mm=Some(out.outer_margin_mm.map_or(margin,|old|old.hull(margin)));
            }
            if let (Some(g),Some(out))=(&q.gauge,&mut o.gauge){let v=gauge_clearance(q,g,b,v)?;out.outer_radial_clearance_mm=Some(out.outer_radial_clearance_mm.map_or(v,|old|old.hull(v)));}
        }
        for (q,o) in slabs.iter().zip(&mut r.slab_zones){
            let (v,_,_)=slab_width(q,b)?;o.outer_width_mm=Some(o.outer_width_mm.map_or(v,|old|old.hull(v)));
        }
        for (g,o) in groups.iter().zip(&mut r.axis_groups){
            let v=group_excess(g,zones,b)?;
            o.outer_max_excess_mm=Some(o.outer_max_excess_mm.map_or(v,|old|old.hull(v)));
            if v.0>0.{o.excluded_boxes+=1;}else if v.1<=0.{o.included_boxes+=1;}else{o.unresolved_boxes+=1;}
        }Ok(())
    };
    while let Some((mut b,depth))=pending.pop(){
        if report.visited_nodes>=p.max_nodes{
            report.budget_exhausted=true;retain(&b,&mut report)?;
            for (rest,_) in pending.drain(..){retain(&rest,&mut report)?}
            break
        }
        report.visited_nodes+=1;
        if !contract(&mut b,rows,p.contraction_passes)?{report.discarded_infeasible_boxes+=1;continue}
        let (excluded,boundary_full)=boundary_state(zones,required_gauges,&b)?;
        if excluded{report.boundary_excluded_boxes+=1;report.discarded_infeasible_boxes+=1;continue}
        let (accept_excluded,accept_full)=acceptance_state(acceptance,probes,zones,slabs,groups,&b)?;
        if accept_excluded{report.acceptance_excluded_boxes+=1;report.discarded_infeasible_boxes+=1;continue}
        let full=boundary_full&&accept_full&&rows.iter().all(|r|r.allowed.contains(projection(&r.coefficients,&b,0.)));
        let values:Vec<_>=b.iter().map(|x|x.midpoint()).collect();
        let points:Vec<_>=values.iter().map(|&x|Interval(x,x)).collect();
        if rows.iter().all(|r|r.allowed.contains(projection(&r.coefficients,&points,0.)))&&boundary_state(zones,required_gauges,&points)?.1&&acceptance_state(acceptance,probes,zones,slabs,groups,&points)?.1{
            report.feasible_midpoints+=1;
            if report.first_witness.is_none(){report.first_witness=Some(values.clone());}
            for (q,o) in probes.iter().zip(&mut report.outputs){record_witness(q,o,&values)?;}
            for (q,o) in zones.iter().zip(&mut report.axis_zones){zone_witness(q,o,&values)?;}
            for (q,o) in slabs.iter().zip(&mut report.slab_zones){slab_witness(q,o,&values)?;}
            for (g,o) in groups.iter().zip(&mut report.axis_groups){group_witness(g,o,zones,&points,&values)?;}
        }
        if full{
            report.fully_feasible_boxes+=1;
            // Every point of this box meets every linear band; extrema of
            // each probe occur at independently selected signed corners.
            for (q,o) in probes.iter().zip(&mut report.outputs){
                let low:Vec<_>=q.coefficients.iter().zip(&b).map(|(c,v)|if *c>=0.{v.0}else{v.1}).collect();
                let high:Vec<_>=q.coefficients.iter().zip(&b).map(|(c,v)|if *c>=0.{v.1}else{v.0}).collect();
                record_witness(q,o,&low)?;record_witness(q,o,&high)?;
            }
            // Every corner used here is jointly feasible. Never assemble
            // a synthetic radial vector from unrelated scalar extrema.
            for (q,o) in zones.iter().zip(&mut report.axis_zones){
                for c in q.stations.iter().flatten(){
                    for sign in [-1.,1.]{
                        let v:Vec<_>=c.coefficients.iter().zip(&b).map(|(a,x)|if sign*a>=0.{x.1}else{x.0}).collect();
                        zone_witness(q,o,&v)?;
                    }
                }
                if let Some(m)=&q.material{
                    for sign in [-1.,1.]{
                        let v:Vec<_>=m.size.coefficients.iter().zip(&b).map(|(a,x)|if sign*a>=0.{x.1}else{x.0}).collect();
                        zone_witness(q,o,&v)?;
                    }
                }
            }
            // Max over affine pair differences; the governing signed corner
            // of a wholly feasible box is itself a feasible joint witness.
            for (q,o) in slabs.iter().zip(&mut report.slab_zones){
                let (_,i,sign)=slab_width(q,&b)?;
                let v:Vec<_>=q.differences[i].coefficients.iter().zip(&b).map(|(a,x)|if sign*a>=0.{x.1}else{x.0}).collect();
                slab_witness(q,o,&v)?;
            }
            // Even when mate bands contain the entire box, the common
            // pattern inequalities can still require spatial subdivision.
            let mut mixed=false;
            for g in groups{let v=group_excess(g,zones,&b)?;if v.0<=0.&&v.1>0.{mixed=true;}}
            if !mixed{retain(&b,&mut report)?;continue}
        }
        let split=(0..n).filter(|&j|original_width[j]>0.&&b[j].width()/original_width[j]>p.relative_box_width&&
            b[j].midpoint()>b[j].0&&b[j].midpoint()<b[j].1)
            .max_by(|&i,&j|(b[i].width()/original_width[i]).total_cmp(&(b[j].width()/original_width[j])));
        if depth>=p.max_depth||split.is_none(){retain(&b,&mut report)?;continue}
        if let Some(j)=split{let mid=b[j].midpoint();let mut right=b.clone();right[j].0=mid;b[j].1=mid;
            pending.push((right,depth+1));pending.push((b,depth+1));}
    }
    for o in &mut report.outputs{o.outer_bounds_within_limits=o.outer_bounds_mm.map(|b|o.limits_mm.contains(b));}
    for o in &mut report.axis_zones{
        o.outer_bounds_within_limit=o.outer_diameter_mm.map(|b|b.1<=o.diameter_limit_mm);
        if let Some(m)=&mut o.material{m.outer_joint_within_limits=m.outer_size_mm.zip(m.outer_margin_mm).map(|(size,margin)|m.size_limits_mm.contains(size)&&margin.1<=0.);}
        if let Some(g)=&mut o.gauge{
            let physical=o.material.as_ref().and_then(|m|m.outer_size_mm).is_some_and(|size|size.0>0.);
            g.outer_clearance_nonnegative=g.outer_radial_clearance_mm.map(|c|physical&&c.0>=0.);
            g.status=if g.outer_radial_clearance_mm.is_none(){"assembly_infeasible_or_no_retained_region"}
                else if physical&&g.outer_radial_clearance_mm.is_some_and(|c|c.1<0.){"all_retained_configurations_radially_interfere"}
                else if g.outer_clearance_nonnegative==Some(true){"conditional_radial_clearance_nonnegative"}
                else if g.passing_witness.is_some()&&g.interference_witness.is_some(){"both_radial_outcomes_witnessed"}
                else if g.passing_witness.is_some(){"radial_pass_witness_found"}
                else if g.interference_witness.is_some(){"radial_interference_witness_found"}else{"radial_clearance_unresolved"};
        }
    }
    for o in &mut report.slab_zones{o.outer_bounds_within_limit=o.outer_width_mm.map(|b|b.1<=o.width_limit_mm);}
    for g in &mut report.axis_groups{
        g.status=if report.retained_boxes==0{"assembly_infeasible_in_linear_model"}
            else if g.excluded_boxes==report.retained_boxes{"no_joint_configuration_in_reviewed_domain"}
            else if g.included_boxes==report.retained_boxes{"all_retained_configurations_conditionally_included"}
            else if g.joint_pass_witness.is_some(){"joint_configuration_witness_found"}
            else{"joint_configuration_unresolved"};
    }
    report.status=if report.retained_boxes==0{"infeasible_in_reviewed_linear_model"}
        else if report.feasible_midpoints>0||report.fully_feasible_boxes>0{"feasible_witness_found_outer_bounds_conservative"}
        else{"feasibility_unresolved_outer_bounds_conservative"};
    Ok(report)
}
