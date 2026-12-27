//! Structural support of the compiled first-order acceptance model.
//! No numerical differentiation, stochastic attribution or physical contact inference.
use crate::floating_case_qualification::Context;
use serde::Serialize;
use std::collections::BTreeSet;
use tolerance_core::bounded_envelope as be;

#[derive(Debug,Serialize)]
pub struct Factor{
    pub id:String,pub kind:&'static str,pub index:usize,pub unit:String,
    pub selected:bool,pub required:bool,pub row_count:usize,
    pub adjustable_columns:Vec<usize>,
}
#[derive(Debug,Serialize)]
pub struct DirectLink{
    pub factor_index:usize,pub nonzero_rows:usize,pub coefficient_range:[f64;2],
}
#[derive(Debug,Serialize)]
pub struct Variable{
    pub variable_id:String,pub unit:String,pub lower:f64,pub upper:f64,pub fixed_in_reviewed_domain:bool,pub direct_links:Vec<DirectLink>,
    pub direct_selected_factors:Vec<usize>,pub potential_indirect_selected_factors:Vec<usize>,
    pub reachable_adjustable_columns:Vec<usize>,
}
#[derive(Debug,Serialize)]
pub struct PairCandidate{
    pub variable_ids:[String;2],pub shared_direct_selected_count:usize,pub shared_possible_selected_count:usize,
}
#[derive(Debug,Serialize)]
pub struct Report{
    pub basis:&'static str,pub factors:Vec<Factor>,pub variables:Vec<Variable>,
    pub pair_candidates:Vec<PairCandidate>,pub total_pair_candidates:usize,
}
struct Input<'a>{f:Factor,rows:Vec<&'a [f64]>}
fn add<'a>(list:&mut Vec<Input<'a>>,kind:&'static str,index:usize,id:String,unit:String,selected:bool,required:bool,rows:Vec<&'a [f64]>){
    list.push(Input{f:Factor{id,kind,index,unit,selected,required,row_count:rows.len(),adjustable_columns:Vec::new()},rows});
}
fn root(parent:&[usize],mut i:usize)->usize{while parent[i]!=i{i=parent[i]}i}
pub(crate) fn build(c:&Context<'_>,a:&be::Acceptance)->Report{
    let s=c.scenario;let d=c.system.free_occurrences.len()*6;let end=d+s.variables.len();let n=c.domain.len();
    let mut inputs=Vec::new();
    for (i,row) in c.rows.iter().enumerate(){
        let (id,unit)=if let Some(desc)=c.system.rows.get(i){
            (desc.id.clone(),if desc.rhs_unit=="mm"{"normalized_translation".into()}else{desc.rhs_unit.to_owned()})
        }else{(c.frames.iter().find_map(|f|f.stage_row_indices.iter().enumerate().find(|(_,rows)|rows.contains(&i))
                .map(|(stage,_)|format!("datum/{}/stage_index/{stage}/row/{i}",f.id))).unwrap_or_else(||format!("datum_locator/{i}")),"mm".into())};
        add(&mut inputs,"assembly_row",i,id,unit,false,true,vec![&row.coefficients]);
    }
    let mut axes:BTreeSet<usize>=a.axes.iter().chain(&a.gauges).copied().collect();
    for &i in &a.groups{axes.extend(c.groups[i].axis_indices.iter().copied());}
    let all_axes:BTreeSet<_>=axes.iter().chain(c.required).copied().collect();
    for i in all_axes{
        let q=&c.zones[i];let selected=axes.contains(&i);let required=c.required.contains(&i);
        let label=s.axis_positions.get(i).map(|a|format!("axis/{}/compiled/{i}",a.id)).or_else(||
            c.frames.iter().find_map(|f|f.stage_boundary_indices.iter().position(|x|*x==Some(i)).map(|stage|format!("datum/{}/stage_index/{stage}/zone/{i}",f.id))))
            .unwrap_or_else(||format!("zone/{i}"));
        // One norm/size acceptance factor may couple several affine rows.
        add(&mut inputs,"axis_radial",i,format!("{label}/radial"),"mm".into(),selected,required,
            q.stations.iter().flatten().map(|x|x.coefficients.as_slice()).collect());
        if let Some(m)=&q.material{
            add(&mut inputs,"axis_size",i,format!("{label}/size"),"mm".into(),selected,required,vec![&m.size.coefficients]);
        }
    }
    for &i in &a.probes{add(&mut inputs,"probe",i,s.measurements.get(i).map(|m|format!("dimension/{}/probe/{i}",m.id)).or_else(||c.profile_fields.iter().find(|f|f.probe_indices.contains(&i)).map(|f|format!("profile/{}/probe/{i}",f.id))).unwrap_or_else(||format!("probe/{i}")),"mm".into(),true,false,vec![&c.probes[i].coefficients]);}
    for &i in &a.slabs{add(&mut inputs,"slab",i,s.planar_slabs.get(i).map(|m|format!("planar/{}/slab/{i}",m.id)).or_else(||c.cylinder_fields.iter().find(|f|f.roundness_slab_indices.contains(&i)||f.cylindricity_slab_index==Some(i)).map(|f|format!("cylindrical/{}/slab/{i}",f.id))).unwrap_or_else(||format!("slab/{i}")),"mm".into(),true,false,c.slabs[i].differences.iter().map(|x|x.coefficients.as_slice()).collect());}
    // Union adjustable columns within each factor, not via a manufacturing
    // variable (manufacturing values are fixed when qualifying a case).
    // Join radial and size factors of one zone because bonus/gauge acceptance
    // can couple them. Zero-width adjustable columns cannot propagate changes.
    let mut parent:Vec<usize>=(0..n).collect();
    let adjustable=|i:usize| (i<d||i>=end)&&c.domain[i].0<c.domain[i].1;
    for x in &mut inputs{
        let cols:BTreeSet<_>=x.rows.iter().flat_map(|r|r.iter().enumerate().filter_map(|(i,v)|(*v!=0.0&&adjustable(i)).then_some(i))).collect();
        x.f.adjustable_columns=cols.into_iter().collect();
        if let Some(&first)=x.f.adjustable_columns.first(){for &j in &x.f.adjustable_columns{let p=root(&parent,j);let r=root(&parent,first);parent[p]=r;}}
    }
    for i in 1..inputs.len(){
        if inputs[i].f.kind=="axis_size"&&inputs[i-1].f.kind=="axis_radial"&&inputs[i].f.index==inputs[i-1].f.index{
            if let (Some(&x),Some(&y))=(inputs[i-1].f.adjustable_columns.first(),inputs[i].f.adjustable_columns.first()){
                let p=root(&parent,x);let r=root(&parent,y);parent[p]=r;
            }
        }
    }
    let mut variables=Vec::new();
    for (j,v) in s.variables.iter().enumerate(){
        let mut links=Vec::new();let mut direct=Vec::new();let mut components=BTreeSet::new();
        for (i,x) in inputs.iter().enumerate(){
            let mut count=0;let(mut lo,mut hi)=(f64::INFINITY,f64::NEG_INFINITY);
            for row in &x.rows{let z=row[d+j];if z!=0.0{count+=1;lo=lo.min(z);hi=hi.max(z);}}
            if count>0{
                links.push(DirectLink{factor_index:i,nonzero_rows:count,coefficient_range:[lo,hi]});
                if x.f.selected{direct.push(i);}
                components.extend(x.f.adjustable_columns.iter().map(|&k|root(&parent,k)));
                // Size and radial components can interact even when a
                // manufacturing variable appears only in one of the two.
                if matches!(x.f.kind,"axis_size"|"axis_radial"){
                    for other in &inputs[i.saturating_sub(1)..(i+2).min(inputs.len())]{
                        if other.f.index==x.f.index&&matches!(other.f.kind,"axis_size"|"axis_radial"){
                            components.extend(other.f.adjustable_columns.iter().map(|&k|root(&parent,k)));
                        }
                    }
                }
            }
        }
        let indirect=inputs.iter().enumerate().filter(|(i,x)|x.f.selected&&!direct.contains(i)&&
            (x.f.adjustable_columns.iter().any(|&k|components.contains(&root(&parent,k)))||
             (matches!(x.f.kind,"axis_size"|"axis_radial")&&direct.iter().any(|&j|inputs[j].f.index==x.f.index&&matches!(inputs[j].f.kind,"axis_size"|"axis_radial")))))
            .map(|(i,_)|i).collect();
        let reachable=(0..n).filter(|&i|adjustable(i)&&components.contains(&root(&parent,i))).collect();
        variables.push(Variable{variable_id:v.id.clone(),unit:v.unit.clone(),lower:v.lower,upper:v.upper,fixed_in_reviewed_domain:v.lower==v.upper,direct_links:links,direct_selected_factors:direct,
            potential_indirect_selected_factors:indirect,reachable_adjustable_columns:reachable});
    }
    let supports:Vec<BTreeSet<usize>>=variables.iter().map(|v|v.direct_selected_factors.iter().chain(&v.potential_indirect_selected_factors).copied().collect()).collect();
    let mut candidates=Vec::new();
    for i in 0..variables.len(){for j in i+1..variables.len(){
        if variables[i].fixed_in_reviewed_domain||variables[j].fixed_in_reviewed_domain{continue}
        let shared=supports[i].intersection(&supports[j]).count();
        if shared==0{continue}
        let direct=variables[i].direct_selected_factors.iter().filter(|k|variables[j].direct_selected_factors.binary_search(k).is_ok()).count();
        candidates.push(PairCandidate{variable_ids:[variables[i].variable_id.clone(),variables[j].variable_id.clone()],shared_direct_selected_count:direct,shared_possible_selected_count:shared});
    }}
    candidates.sort_by(|a,b|b.shared_direct_selected_count.cmp(&a.shared_direct_selected_count).then(b.shared_possible_selected_count.cmp(&a.shared_possible_selected_count)).then(a.variable_ids.cmp(&b.variable_ids)));
    let total=candidates.len();candidates.truncate(64);
    Report{basis:"Structural nonzero coefficient support in compiled first-order model. Factor indices refer to this report; original probe/zone/slab indices match acceptance and trace inventory. Ranges summarize signed nonzero affine coefficients in the factor unit per variable unit, not combined effects. Adjustable support is conservative factor connectivity, not causal influence, rank, magnitude or proof of interaction. Pair screening suggests review only; no automatic step, distribution or approval.",factors:inputs.into_iter().map(|x|x.f).collect(),variables,pair_candidates:candidates,total_pair_candidates:total}
}

/** Map a reviewed target's compiled acceptance scope to structural factors.
 * Group indices expand to their actual shared-pose member zones. */
pub(crate) fn selected_factor_indices(c:&Context<'_>,a:&be::Acceptance,r:&Report)->Vec<usize>{
    let mut axes:BTreeSet<usize>=a.axes.iter().chain(&a.gauges).copied().collect();
    for &i in &a.groups{axes.extend(c.groups[i].axis_indices.iter().copied());}
    r.factors.iter().enumerate().filter(|(_,f)|match f.kind{
        "probe"=>a.probes.contains(&f.index),
        "slab"=>a.slabs.contains(&f.index),
        "axis_radial"|"axis_size"=>axes.contains(&f.index),
        _=>false,
    }).map(|(i,_)|i).collect()
}
