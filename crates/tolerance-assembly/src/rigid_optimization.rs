//! Finite reviewed process/tolerance option search. All alternatives reuse
//! identical joint sample rows and the prepared nonlinear assembly model.
//! Catalog options are user-provided assumptions, not inferred capability.
use crate::{contact::TrimInput,fit::CylinderTrimInput,rigid_quality::{self,Outcome}};
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::{pareto::{self,Point},process_records};
use tolerance_drafton_bridge::exchange::ValidatedScene;

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{pub quality:rigid_quality::Scenario,pub policy:Policy}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{
    pub reviewer:String,pub cost_model_source:String,pub currency:String,
    pub confirmed_additive_costs:bool,pub confirmed_affine_process_assumption:bool,
    /// Screening uses the option manufacturing interval, not the numeric
    /// assembly model domain or the functional output limits.
    pub screen_outside_manufacturing_interval:bool,
    pub fixed_cost_per_attempt:f64,pub reject_disposition_cost_per_attempt:f64,
    pub minimum_verified_pass_fraction:f64,pub maximum_combinations:usize,
    pub variables:Vec<Choices>,
}
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Choices{
    pub variable_id:String,pub unit:String,pub reference_center:f64,pub baseline_option_id:String,
    pub options:Vec<OptionSpec>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct OptionSpec{
    pub id:String,pub process:String,pub grade:String,pub source:String,
    /// Affine hypothetical process transform: center + relative_scale *
    /// (original record - reference_center). Positive scale preserves sign
    /// and the joint row/correlation structure under affine transformations.
    pub center:f64,pub relative_scale:f64,
    pub manufacturing_interval:[f64;2],pub cost_per_attempt:f64,
}
struct Design{
    selection:Vec<usize>,cost:f64,pass:usize,reject:usize,unknown:usize,
    screen:usize,functional:usize,size:usize,outside:usize,nonphysical:usize,unverified:usize,errors:usize,
    spec_misses:usize,outcomes:Vec<i8>,
}
impl Design{
    fn new(selection:Vec<usize>,cost:f64,records:usize)->Self{
        Self{selection,cost,pass:0,reject:0,unknown:0,screen:0,functional:0,size:0,outside:0,nonphysical:0,unverified:0,errors:0,spec_misses:0,outcomes:Vec::with_capacity(records)}
    }
    fn record(&mut self,v:i8){self.outcomes.push(v);match v{1=>self.pass+=1,0=>self.reject+=1,_=>self.unknown+=1}}
    fn point(&self)->Point{let n=self.outcomes.len() as f64;Point{cost:self.cost,lower_pass:self.pass as f64/n,upper_pass:(self.pass+self.unknown) as f64/n}}
    fn good_cost(&self,penalty:f64)->[Option<f64>;2]{
        let n=self.outcomes.len() as f64;let p=self.point();
        let lo=self.cost+penalty*self.reject as f64/n;
        let hi=self.cost+penalty*(self.reject+self.unknown) as f64/n;
        let div=|c:f64,y:f64|if y>0.{let v=c/y;v.is_finite().then_some(v)}else{None};
        [div(lo,p.upper_pass),div(hi,p.lower_pass)]
    }
}
fn name(s:&str)->bool{!s.trim().is_empty()}
fn valid_cost(x:f64)->bool{x.is_finite()&&x>=0.&&x<=1e12}
pub fn evaluate(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&Scenario)->Result<Value,String>{
    let p=&s.policy;let q=&s.quality;
    if !name(&p.reviewer)||!name(&p.cost_model_source)||!name(&p.currency)||!p.confirmed_additive_costs||
        !p.confirmed_affine_process_assumption||!valid_cost(p.fixed_cost_per_attempt)||!valid_cost(p.reject_disposition_cost_per_attempt)||
        !p.minimum_verified_pass_fraction.is_finite()||!(0.0..=1.0).contains(&p.minimum_verified_pass_fraction)||
        p.maximum_combinations==0||p.maximum_combinations>64||p.variables.is_empty()||p.variables.len()>16||
        q.sensitivity_steps.is_some(){
        return Err("invalid optimization policy; use a reviewed explicit process/cost model and omit local sensitivity steps".into())
    }
    let model=rigid_quality::validated(scene,planes,cylinders,q)?;
    let mut seen=BTreeSet::new();let mut groups=Vec::new();let mut baseline=Vec::new();let mut combinations=1usize;
    let vars:BTreeMap<_,_>=q.variables.iter().enumerate().map(|(i,v)|(v.id.as_str(),i)).collect();
    for g in &p.variables{
        let i=*vars.get(g.variable_id.as_str()).ok_or("unknown process option variable")?;
        let v=&q.variables[i];
        if !seen.insert(i)||g.unit!=v.unit||!g.reference_center.is_finite()||g.reference_center.abs()>1e12||
            g.options.is_empty()||g.options.len()>8||!name(&g.baseline_option_id){return Err("invalid or duplicate process option group".into())}
        let mut ids=BTreeSet::new();let mut base=None;
        for (j,o) in g.options.iter().enumerate(){
            if !name(&o.id)||!ids.insert(&o.id)||!name(&o.process)||!name(&o.grade)||!name(&o.source)||
                !o.center.is_finite()||o.center.abs()>1e12||!o.relative_scale.is_finite()||o.relative_scale<=0.||o.relative_scale>1e6||
                o.manufacturing_interval.iter().any(|x|!x.is_finite())||o.manufacturing_interval[0]>=o.manufacturing_interval[1]||
                o.manufacturing_interval[0]<v.lower||o.manufacturing_interval[1]>v.upper||!valid_cost(o.cost_per_attempt){
                return Err("invalid process option or manufacturing interval outside reviewed model domain".into())
            }
            if o.id==g.baseline_option_id{
                if o.center!=g.reference_center||o.relative_scale!=1.{return Err("baseline option must preserve the original joint process record".into())}
                base=Some(j);
            }
        }
        baseline.push(base.ok_or("missing baseline process option")?);groups.push(i);
        combinations=combinations.checked_mul(g.options.len()).ok_or("combination count overflow")?;
        if combinations>p.maximum_combinations{return Err("finite design space exceeds policy maximum; narrow option lists explicitly".into())}
    }
    let meta=process_records::metadata(&q.process)?;
    if meta.records>512||model.estimated_work(q,meta.records.saturating_mul(combinations))>30_000_000{
        return Err("paired nonlinear option search exceeds 512 records / 30M estimated mate residual evaluations".into())
    }
    let mut records=Vec::<Vec<f64>>::new();
    let meta=process_records::visit(&q.process,q.variables.len(),512,|x|{records.push(x.to_vec());Ok(())})?;
    let mut designs=Vec::with_capacity(combinations);let mut baseline_index=None;
    for index in 0..combinations{
        let mut rem=index;let mut chosen=Vec::new();let mut cost=p.fixed_cost_per_attempt;
        for g in &p.variables{let j=rem%g.options.len();rem/=g.options.len();chosen.push(j);cost+=g.options[j].cost_per_attempt;}
        if !cost.is_finite(){return Err("combined attempt cost overflow".into())}
        if chosen==baseline{baseline_index=Some(index);}
        let mut result=Design::new(chosen,cost,records.len());
        for original in &records{
            let mut x=original.clone();let mut misses=false;
            for (k,g) in p.variables.iter().enumerate(){
                let o=&g.options[result.selection[k]];let i=groups[k];
                // Identity must be bit-for-bit preserving, not a subtract/add roundtrip.
                x[i]=if o.center==g.reference_center&&o.relative_scale==1.{original[i]}
                    else{o.center+o.relative_scale*(original[i]-g.reference_center)};
                if x[i].is_finite()&&(x[i]<o.manufacturing_interval[0]||x[i]>o.manufacturing_interval[1]){misses=true}
            }
            if x.iter().any(|x|!x.is_finite()){result.errors+=1;result.record(-1);continue}
            if misses{result.spec_misses+=1;}
            if misses&&p.screen_outside_manufacturing_interval{
                result.screen+=1;result.record(0);continue
            }
            if x.iter().zip(&q.variables).any(|(x,v)|*x<v.lower||*x>v.upper){result.outside+=1;result.record(-1);continue}
            match model.sample(&x){
                Ok(Outcome::Verified{values,..})=>{
                    if values.len()!=q.measurements.len(){result.errors+=1;result.record(-1);continue}
                    let pass=values.iter().zip(&q.measurements).all(|(v,m)|*v>=m.limits_mm[0]&&*v<=m.limits_mm[1]);
                    if pass{result.record(1)}else{result.functional+=1;result.record(0)}
                }
                Ok(Outcome::Impossible(_))=>{result.size+=1;result.record(0)}
                Ok(Outcome::NonPhysical(_))=>{result.nonphysical+=1;result.record(-1)}
                Ok(Outcome::Unverified(_))=>{result.unverified+=1;result.record(-1)}
                Err(_)=>{result.errors+=1;result.record(-1)}
            }
        }
        if result.pass+result.reject+result.unknown!=records.len(){return Err("paired outcome accounting mismatch".into())}
        designs.push(result);
    }
    let baseline_index=baseline_index.ok_or("missing enumerated baseline")?;
    let points:Vec<_>=designs.iter().map(Design::point).collect();let fronts=pareto::fronts(&points)?;
    // A feasible conservative recommendation minimizes upper scenario cost
    // per accepted unit under the explicit verified-pass lower target.
    let selected=designs.iter().enumerate().filter_map(|(i,d)|{
        if d.point().lower_pass<p.minimum_verified_pass_fraction{return None}
        d.good_cost(p.reject_disposition_cost_per_attempt)[1].map(|cost|(i,cost))
    }).min_by(|a,b|a.1.total_cmp(&b.1).then(a.0.cmp(&b.0))).map(|(i,_)|i);
    let base=&designs[baseline_index];let mut rows=Vec::new();
    for (i,d) in designs.iter().enumerate(){
        let point=d.point();let (improved,degraded,unknown,delta)=if i==baseline_index{(0,0,base.unknown,[0.,0.])}else{pareto::paired_delta(&base.outcomes,&d.outcomes)?};
        let choices:Vec<_>=p.variables.iter().zip(&d.selection).map(|(g,&j)|json!({"variable_id":g.variable_id,"unit":g.unit,
            "reference_center":g.reference_center,"option":g.options[j]})).collect();
        let n=records.len() as f64;
        rows.push(json!({"design_id":i,"is_baseline":i==baseline_index,"choices":choices,
            "cost_per_attempt":d.cost,"cost_per_accepted_unit_bounds":d.good_cost(p.reject_disposition_cost_per_attempt),
            "verified_pass":d.pass,"workflow_reject":d.reject,"unknown":d.unknown,
            "pass_fraction_bounds":[point.lower_pass,point.upper_pass],"workflow_rejection_ppm_bounds":[d.reject as f64/n*1e6,(d.reject+d.unknown) as f64/n*1e6],
            "manufacturing_interval_miss_records":d.spec_misses,"manufacturing_screen_rejects":d.screen,
            "functional_rejects":d.functional,"radial_size_rejects":d.size,
            "out_of_domain":d.outside,"nonphysical_size_unknown":d.nonphysical,"local_pose_unverified":d.unverified,"evaluation_error":d.errors,
            "paired_against_baseline":{"known_improvements":improved,"known_degradations":degraded,"unresolved_pairs":unknown,"pass_fraction_delta_bounds":delta},
            "record_outcomes":d.outcomes,"conservative_pareto":fronts.conservative.contains(&i),"possibly_efficient":fronts.possibly_efficient.contains(&i),
            "meets_verified_pass_target":point.lower_pass>=p.minimum_verified_pass_fraction}));
    }
    Ok(json!({"document_key":scene.document_key,"reviewer":p.reviewer,"cost_model_source":p.cost_model_source,"currency":p.currency,
        "process":meta,"design_count":combinations,"baseline_design_id":baseline_index,"recommended_design_id":selected,
        "minimum_verified_pass_fraction":p.minimum_verified_pass_fraction,"fixed_cost_per_attempt":p.fixed_cost_per_attempt,
        "reject_disposition_cost_per_attempt":p.reject_disposition_cost_per_attempt,"screen_outside_manufacturing_interval":p.screen_outside_manufacturing_interval,
        "outcome_codes":{"-1":"unknown","0":"workflow_reject","1":"verified_pass"},"conservative_pareto_design_ids":fronts.conservative,"possibly_efficient_design_ids":fronts.possibly_efficient,"designs":rows,
        "status":"finite_paired_nonlinear_process_option_search_requires_engineering_review",
        "limitations":"Enumerated explicit alternatives only. Same original joint record rows with positive affine option transformations; empirical transformations are hypothetical, not observed new processes. Manufacturing intervals are explicit screen rules only, never inferred from distributions. Costs assume additive per-attempt quotes and one reject disposition surcharge; no rework loop. Workflow pass is at the returned local pose; all unknown cases bound outcomes. Pareto ranking is on attempt cost and verified-pass lower bound, possible efficiency uses interval dominance. Recommendation minimizes upper cost per accepted unit among enumerated options meeting the verified-pass target, not globally optimal or automatically approved."}))
}
