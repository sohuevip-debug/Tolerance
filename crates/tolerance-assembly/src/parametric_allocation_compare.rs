//! Paired before/after allocation contrast using identical process records.
//! Existing local pose/measurement kernel only; no second optimization engine.
//! Unknowns are not rejects or passes, and bounds describe these records only.
use serde::{Deserialize,Serialize};
use tolerance_core::process_records::Metadata;
use tolerance_drafton_bridge::exchange::Exchange;
use crate::{parametric_allocation::{Level,Policy},parametric_quality::ProcessInput,
    parametric_propagation::{Scenario,Model,CaseReport,Value},parametric_pose};
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Choice{pub variable_id:String,pub before:Level,pub after:Level}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub model:Scenario,pub process:ProcessInput,pub changes:Vec<Choice>,pub policy:Policy,
    pub comparison_id:String,pub reviewer:String,pub evidence:String,pub max_transition_examples:usize,
}
#[derive(Clone,Copy,Debug,PartialEq,Eq,Serialize)]
#[serde(rename_all="snake_case")]
pub enum Classification{Pass,Fail,Unknown}
impl Classification{
    fn index(self)->usize{match self{Self::Pass=>0,Self::Fail=>1,Self::Unknown=>2}}
    fn range(self)->[i64;2]{match self{Self::Pass=>[1,1],Self::Fail=>[0,0],Self::Unknown=>[0,1]}}
}
#[derive(Debug,Serialize)]
pub struct Contrast{
    /// Rows = before, columns = after, both ordered pass/fail/unknown.
    pub transition_counts:[[usize;3];3],
    pub before_pass_fraction_bounds:[f64;2],pub after_pass_fraction_bounds:[f64;2],
    pub paired_pass_fraction_change_bounds:[f64;2],
    pub both_known:usize,pub observed_recoveries:usize,pub observed_regressions:usize,
}
#[derive(Default)]
struct Counts{table:[[usize;3];3],lo:i64,hi:i64}
impl Counts{
    fn add(&mut self,a:Classification,b:Classification){
        self.table[a.index()][b.index()]+=1;
        let x=a.range();let y=b.range();self.lo+=y[0]-x[1];self.hi+=y[1]-x[0];
    }
    fn finish(self,n:usize)->Contrast{
        let row=|i:usize|self.table[i].iter().sum::<usize>();
        let col=|j:usize|self.table.iter().map(|r|r[j]).sum::<usize>();
        let ratio=|k:usize|k as f64/n as f64;
        Contrast{before_pass_fraction_bounds:[ratio(row(0)),ratio(row(0)+row(2))],
            after_pass_fraction_bounds:[ratio(col(0)),ratio(col(0)+col(2))],
            paired_pass_fraction_change_bounds:[self.lo as f64/n as f64,self.hi as f64/n as f64],
            both_known:self.table[0][0]+self.table[0][1]+self.table[1][0]+self.table[1][1],
            observed_recoveries:self.table[1][0],observed_regressions:self.table[0][1],transition_counts:self.table}
    }
}
#[derive(Default)]
struct Deltas{n:usize,mean:f64,lo:Option<f64>,hi:Option<f64>}
impl Deltas{
    fn add(&mut self,x:f64)->Result<(),String>{
        if !x.is_finite(){return Err("paired difference overflow".into())}
        self.n+=1;
        let n=self.n as f64;
        self.mean=self.mean*((n-1.0)/n)+x/n;
        if !self.mean.is_finite(){return Err("paired mean overflow".into())}
        self.lo=Some(self.lo.map_or(x,|v|v.min(x)));self.hi=Some(self.hi.map_or(x,|v|v.max(x)));
        Ok(())
    }
}
#[derive(Debug,Serialize)]
pub struct TargetContrast{
    pub measurement_id:String,pub limits_mm:[f64;2],pub required_pass_fraction:f64,pub pass:Contrast,
    /// Before/after rows and columns: below lower, within, above upper, unknown.
    pub limit_side_transition_counts:[[usize;4];4],
    pub jointly_resolved_records:usize,pub observed_mean_value_change_mm:Option<f64>,
    pub observed_value_change_range_mm:Option<[f64;2]>,pub observed_mean_signed_margin_change_mm:Option<f64>,
    pub observed_signed_margin_change_range_mm:Option<[f64;2]>,
    pub worst_paired_before_margin_mm:Option<f64>,pub worst_paired_after_margin_mm:Option<f64>,
}
#[derive(Debug,Serialize)]
pub struct Example{
    pub record_index:usize,pub before_joint:Classification,pub after_joint:Classification,
    pub before_status:&'static str,pub after_status:&'static str,
    pub before_values:Option<Vec<Value>>,pub after_values:Option<Vec<Value>>,
    pub raw_offsets:Vec<f64>,pub before_violation_count:Option<usize>,pub after_violation_count:Option<usize>,
}
#[derive(Default,Debug,Serialize)]
pub struct Diagnostics{pub outside_domain:usize,pub unresolved_local:usize,pub cold_retries:usize}
#[derive(Debug,Serialize)]
pub struct Report{
    pub document_key:String,pub comparison_id:String,pub reviewer:String,pub evidence:String,pub basis:&'static str,
    pub process:Metadata,pub changes:Vec<Choice>,pub cost_unit:String,pub before_cost_per_unit:f64,
    pub after_cost_per_unit:f64,pub cost_change_per_unit:f64,pub nominal_within_limits:bool,
    pub joint:Contrast,pub targets:Vec<TargetContrast>,
    /// Index k gives the number of jointly resolved records with after-before
    /// violation count = k - number of targets.
    pub paired_violation_count_change_histogram:Vec<usize>,pub paired_violation_count_unknown:usize,pub before_diagnostics:Diagnostics,pub after_diagnostics:Diagnostics,
    pub before_meets_sample_policy:bool,pub after_meets_sample_policy:bool,
    pub examples:Vec<Example>,pub omitted_transition_examples:usize,
}
fn fraction(x:f64)->bool{x.is_finite()&&(0.0..=1.0).contains(&x)}
fn level(l:&Level)->bool{
    !l.id.trim().is_empty()&&!l.engineering_evidence.trim().is_empty()&&l.offset_scale.is_finite()&&
        l.offset_scale>0.0&&l.offset_scale<=100.0&&l.cost_per_unit.is_finite()&&(0.0..=1e12).contains(&l.cost_per_unit)
}
fn classify(v:Option<&Value>)->Classification{
    match v{Some(v) if v.within_limits=>Classification::Pass,Some(_)=>Classification::Fail,None=>Classification::Unknown}
}
fn side(v:Option<&Value>,limits:[f64;2])->usize{
    match v{
        Some(q) if q.value_mm<limits[0]=>0,
        Some(q) if q.value_mm>limits[1]=>2,
        Some(_)=>1,None=>3,
    }
}
fn joint(v:Option<&[Value]>)->Classification{
    match v{Some(v) if v.iter().all(|x|x.within_limits)=>Classification::Pass,Some(_)=>Classification::Fail,None=>Classification::Unknown}
}
fn measure(model:&Model<'_>,s:&Scenario,x:Vec<f64>,id:String,warm:Option<&[f64]>,base:Option<&[f64]>,d:&mut Diagnostics)
    ->Result<(Option<Vec<Value>>,&'static str),String>{
    if x.iter().zip(&s.variables).any(|(x,v)|!x.is_finite()||*x<v.lower||*x>v.upper){
        d.outside_domain+=1;return Ok((None,"outside_reviewed_domain"))
    }
    let q:CaseReport=model.solve(id,x,warm,base)?;
    if q.cold_retried{d.cold_retries+=1}
    if let Some(v)=&q.measurements{
        if v.len()!=s.measurements.len()||v.iter().zip(&s.measurements).any(|(v,m)|v.id!=m.id||!v.value_mm.is_finite()){
            return Err("paired measurement identity mismatch".into())
        }
    }else{d.unresolved_local+=1}
    Ok((q.measurements,q.status))
}
pub fn evaluate(exchange:&Exchange,r:Request)->Result<Report,String>{
    let s=&r.model;let p=&r.policy;let n=s.variables.len();let m=s.measurements.len();
    if n==0||n>48||m==0||m>32||r.changes.len()!=n||p.targets.len()!=m||!s.cases.is_empty()||
        r.comparison_id.trim().is_empty()||r.reviewer.trim().is_empty()||r.evidence.trim().is_empty()||
        p.cost_unit.trim().is_empty()||!fraction(p.minimum_joint_pass_fraction)||!fraction(p.max_unknown_fraction)||
        !(2..=256).contains(&p.max_combinations)||!(1..=4096).contains(&p.max_records)||r.max_transition_examples>256{
        return Err("invalid paired allocation request; use two explicitly reviewed choices and no scenario cases".into())
    }
    for (c,v) in r.changes.iter().zip(&s.variables){
        if c.variable_id!=v.id||!level(&c.before)||!level(&c.after){return Err("paired choice identity or cost evidence mismatch".into())}
    }
    for (t,q) in p.targets.iter().zip(&s.measurements){
        if t.measurement_id!=q.id||!fraction(t.minimum_pass_fraction){return Err("paired target policy mismatch".into())}
    }
    let meta=r.process.metadata()?;
    if meta.records==0||meta.records>p.max_records||meta.records.saturating_mul(n.max(m)).saturating_mul(2)>10_000_000{
        return Err("paired allocation work budget exceeded".into())
    }
    parametric_pose::validate_scenario(exchange,&s.assembly)?;
    let planned=1usize.saturating_add(meta.records.saturating_mul(if p.nominal_warm_start{4}else{2}));
    let model=Model::new(exchange,s,planned)?;
    let nominal=model.solve("nominal".into(),vec![0.0;n],None,None)?;
    let base=nominal.measurements.as_ref().map(|v|v.iter().map(|v|v.value_mm).collect::<Vec<_>>());
    let nominal_ok=nominal.measurements.as_ref().is_some_and(|v|v.iter().all(|v|v.within_limits));
    let warm=if p.nominal_warm_start{nominal.solution.as_ref().filter(|q|q.locally_satisfied).map(|q|q.solver.parameters.as_slice())}else{None};
    let ids:Vec<_>=s.variables.iter().map(|v|v.id.clone()).collect();
    let mut total=Counts::default();let mut per:Vec<_>=(0..m).map(|_|Counts::default()).collect();
    let mut deltas:Vec<_>=(0..m).map(|_|Deltas::default()).collect();
    let mut margins:Vec<_>=(0..m).map(|_|Deltas::default()).collect();
    let mut before_margin:Vec<_>=(0..m).map(|_|Deltas::default()).collect();
    let mut after_margin:Vec<_>=(0..m).map(|_|Deltas::default()).collect();
    let mut sides=vec![[[0usize;4];4];m];
    let mut histogram=vec![0usize;2*m+1];let mut histogram_unknown=0;
    let mut da=Diagnostics::default();let mut db=Diagnostics::default();let mut count=0;
    let mut examples=Vec::new();let mut omitted=0;
    let process=r.process.visit(&ids,p.max_records,|raw|{
        if raw.len()!=n||raw.iter().any(|x|!x.is_finite()){return Err("invalid paired base sample".into())}
        let i=count;count+=1;
        let xa=raw.iter().zip(&r.changes).map(|(x,c)|x*c.before.offset_scale).collect();
        let xb=raw.iter().zip(&r.changes).map(|(x,c)|x*c.after.offset_scale).collect();
        let (a,sa)=measure(&model,s,xa,format!("compare/before/{i}"),warm,base.as_deref(),&mut da)?;
        let (b,sb)=measure(&model,s,xb,format!("compare/after/{i}"),warm,base.as_deref(),&mut db)?;
        let ja=joint(a.as_deref());let jb=joint(b.as_deref());total.add(ja,jb);
        let before_violations=a.as_ref().map(|v|v.iter().filter(|q|!q.within_limits).count());
        let after_violations=b.as_ref().map(|v|v.iter().filter(|q|!q.within_limits).count());
        if let Some((before,after))=before_violations.zip(after_violations){
            histogram[m+after-before]+=1;
        }else{histogram_unknown+=1;}
        let mut changed=ja!=jb;
        for j in 0..m{
            let av=a.as_ref().map(|v|&v[j]);let bv=b.as_ref().map(|v|&v[j]);
            let ca=classify(av);let cb=classify(bv);per[j].add(ca,cb);changed|=ca!=cb;
            let sa=side(av,s.measurements[j].limits_mm);let sb=side(bv,s.measurements[j].limits_mm);
            sides[j][sa][sb]+=1;changed|=sa!=sb;
            if let (Some(av),Some(bv))=(av,bv){
                deltas[j].add(bv.value_mm-av.value_mm)?;
                let [lo,hi]=s.measurements[j].limits_mm;
                let margin=|x:f64|(x-lo).min(hi-x);
                let ma=margin(av.value_mm);let mb=margin(bv.value_mm);
                before_margin[j].add(ma)?;after_margin[j].add(mb)?;
                margins[j].add(mb-ma)?;
            }
        }
        if changed||ja==Classification::Unknown||jb==Classification::Unknown{
            if examples.len()<r.max_transition_examples{
                examples.push(Example{record_index:i,before_joint:ja,after_joint:jb,before_status:sa,after_status:sb,before_values:a,after_values:b,
                    raw_offsets:raw.to_vec(),before_violation_count:before_violations,after_violation_count:after_violations});
            }else{omitted+=1;}
        }
        Ok(())
    })?;
    if count!=meta.records||count!=process.records{return Err("paired process record count mismatch".into())}
    let joint=total.finish(count);
    let targets:Vec<_>=per.into_iter().enumerate().map(|(j,c)|{
        let d=&deltas[j];let mrg=&margins[j];
        TargetContrast{measurement_id:s.measurements[j].id.clone(),limits_mm:s.measurements[j].limits_mm,
            required_pass_fraction:p.targets[j].minimum_pass_fraction,pass:c.finish(count),
            limit_side_transition_counts:sides[j],
            jointly_resolved_records:d.n,observed_mean_value_change_mm:(d.n>0).then_some(d.mean),
            observed_value_change_range_mm:d.lo.zip(d.hi).map(|(l,h)|[l,h]),
            observed_mean_signed_margin_change_mm:(mrg.n>0).then_some(mrg.mean),
            observed_signed_margin_change_range_mm:mrg.lo.zip(mrg.hi).map(|(l,h)|[l,h]),
            worst_paired_before_margin_mm:before_margin[j].lo,worst_paired_after_margin_mm:after_margin[j].lo}
    }).collect();
    let meets=|before:bool|{
        let (j,d)=if before{(joint.before_pass_fraction_bounds,&da)}else{(joint.after_pass_fraction_bounds,&db)};
        nominal_ok&&j[0]>=p.minimum_joint_pass_fraction&&
            (d.outside_domain+d.unresolved_local) as f64/count as f64<=p.max_unknown_fraction&&
            targets.iter().all(|t|(if before{t.pass.before_pass_fraction_bounds[0]}else{t.pass.after_pass_fraction_bounds[0]})>=t.required_pass_fraction)
    };
    let (before_meets_sample_policy,after_meets_sample_policy)=(meets(true),meets(false));
    let before_cost_per_unit:f64=r.changes.iter().map(|c|c.before.cost_per_unit).sum();
    let after_cost_per_unit:f64=r.changes.iter().map(|c|c.after.cost_per_unit).sum();
    Ok(Report{document_key:exchange.document_key.clone(),comparison_id:r.comparison_id,reviewer:r.reviewer,evidence:r.evidence,
        basis:"Paired identical process realizations scaled about nominal by two reviewed allocations, independently re-solved from common nominal or cold start. Pass-change bounds and limit-side transitions account for unknown record outcomes; observed margin and simultaneous violation-count changes use jointly resolved records only. Not production yield, global feasibility or approved tolerance changes.",
        process,changes:r.changes,cost_unit:p.cost_unit.clone(),before_cost_per_unit,after_cost_per_unit,
        cost_change_per_unit:after_cost_per_unit-before_cost_per_unit,nominal_within_limits:nominal_ok,joint,targets,
        paired_violation_count_change_histogram:histogram,paired_violation_count_unknown:histogram_unknown,
        before_diagnostics:da,after_diagnostics:db,before_meets_sample_policy,after_meets_sample_policy,examples,omitted_transition_examples:omitted})
}
