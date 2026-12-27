//! Numerical local rank diagnostics, separate from the constrained solve.
//! Signed geometric quantities (not hinge residuals) are differentiated.
//! Active inequality rank is not a mobility or global redundancy certificate.
use super::*;
#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request{
    pub assembly:Scenario,pub active_margin_mm:f64,pub relative_step:f64,
    pub derivative_relative_tolerance:f64,pub derivative_absolute_tolerance:f64,
}
#[derive(Debug,Serialize)]
pub struct Parameter{
    pub solver_index:usize,pub label:String,pub value:f64,pub bounds:[f64;2],
    pub at_lower:bool,pub at_upper:bool,pub differencing:&'static str,
}
#[derive(Debug,Serialize)]
pub struct Row{
    pub contact_id:String,pub a:FaceKey,pub b:FaceKey,pub component:String,pub equality:bool,pub signed_quantity_mm:f64,
    pub state:&'static str,pub derivative:Option<Vec<f64>>,pub derivative_status:&'static str,
}
#[derive(Debug,Serialize)]
pub struct ContactRank{
    pub contact_id:String,pub reliable_active_rows:usize,pub rank_loss_if_rows_removed:usize,
}
#[derive(Debug,Serialize)]
pub struct Diagnostic{
    pub document_key:String,pub basis:&'static str,pub nominal_locally_satisfied:bool,
    pub nominal_max_residual_mm:f64,pub parameters:Vec<Parameter>,pub rows:Vec<Row>,
    pub reliable_equality_rank:usize,pub reliable_equality_and_active_inequality_rank:usize,
    pub equality_rows_complete:bool,pub active_rows_complete:bool,
    pub free_parameters_minus_equality_rank:Option<usize>,pub contacts:Vec<ContactRank>,
}
struct Quantity{contact_id:String,a:FaceKey,b:FaceKey,component:String,equality:bool,value:f64}
fn quantities(s:&Scenario,prepared:&[PreparedMate<'_>],x:&[f64])->Result<Vec<Quantity>,String>{
    let p=poses(s,x)?;let mut out=Vec::new();
    for c in prepared{
        let (_,r)=eval(c,&p,s,x,&|_,_,sample|Ok(sample))?;let m=c.mate;
        let mut push=|component:&str,equality:bool,value:f64|out.push(Quantity{contact_id:m.id.clone(),a:m.a.face.clone(),b:m.b.face.clone(),component:component.into(),equality,value});
        match &m.kind{
            ContactKind::Bilateral{allowed_gap_mm:[lo,hi]} if lo==hi=>push("gap_equality",true,r.signed_gap_mm-*lo),
            ContactKind::Bilateral{allowed_gap_mm:[lo,hi]}=>{
                push("gap_lower",false,r.signed_gap_mm-*lo);push("gap_upper",false,*hi-r.signed_gap_mm);
            }
            ContactKind::Unilateral{minimum_gap_mm:lo}=>push("gap_lower",false,r.signed_gap_mm-*lo),
        }
        let d=sub(r.b_point_mm,r.a_point_mm);
        if m.max_tangential_mm==0.0{
            let t=sub(d,r.a_normal.map(|x|x*r.signed_gap_mm));
            for (i,v) in t.into_iter().enumerate(){push(&format!("tangent_vector_{i}"),true,v);}
        }else{push("tangent_limit",false,m.max_tangential_mm-r.tangential_offset_mm);}
        if m.max_opposition_rad==0.0{
            for (i,v) in add(r.a_normal,r.b_normal).into_iter().enumerate(){push(&format!("opposition_vector_{i}"),true,v*s.rotation_scale_mm);}
        }else{
            let chord=norm(add(r.a_normal,r.b_normal));
            push("opposition_chord_limit",false,(2.0*(m.max_opposition_rad*0.5).sin()-chord)*s.rotation_scale_mm);
        }
        push("pair_distance_limit",false,m.max_pair_distance_mm-r.pair_distance_mm);
    }
    if out.iter().any(|q|!q.value.is_finite()){return Err("invalid diagnostic quantity".into())}
    Ok(out)
}
fn labels(s:&Scenario,prepared:&[PreparedMate<'_>],len:usize)->Vec<String>{
    let mut out=vec![String::new();len];
    for (i,p) in s.parts.iter().enumerate(){
        for (j,name) in ["tx_mm","ty_mm","tz_mm","rx_scaled_mm","ry_scaled_mm","rz_scaled_mm"].iter().enumerate(){
            out[i*6+j]=format!("{}/{}",p.occurrence_key,name);
        }
    }
    for c in prepared{
        for (side,sl) in [("a",&c.a_slide),("b",&c.b_slide)]{
            if let Some(sl)=sl{for (j,k) in ["u_scaled_mm","v_scaled_mm"].iter().enumerate(){out[sl.start+j]=format!("{}/{side}/{k}",c.mate.id);}}
        }
    }
    out
}
pub fn analyze(exchange:&Exchange,r:&Request)->Result<Diagnostic,String>{
    let s=&r.assembly;
    if !r.active_margin_mm.is_finite()||r.active_margin_mm<s.residual_mm||r.active_margin_mm>1.0||
        !r.relative_step.is_finite()||!(1e-10..=1e-3).contains(&r.relative_step)||
        !r.derivative_relative_tolerance.is_finite()||!(0.0..=0.25).contains(&r.derivative_relative_tolerance)||
        !r.derivative_absolute_tolerance.is_finite()||!(0.0..=0.01).contains(&r.derivative_absolute_tolerance){
        return Err("invalid local constraint diagnostic policy".into())
    }
    let patches=parametric::catalog(exchange).map_err(|e|format!("{e:?}"))?;
    let (prepared,mut initial,lower,upper)=prepare(exchange,s,&patches)?;
    let nominal=solve_prepared(s,&|_,_,sample|Ok(sample),None,&prepared,&mut initial,&lower,&upper)?;
    let x=&nominal.solver.parameters;
    let q=quantities(s,&prepared,x)?;
    let names=labels(s,&prepared,x.len());
    let free:Vec<_>=(0..x.len()).filter(|&i|lower[i]<upper[i]).collect();
    let mut parameters=Vec::new();let mut coarse=vec![vec![0.0;free.len()];q.len()];
    let mut fine=coarse.clone();let mut valid=vec![true;q.len()];
    for (j,&i) in free.iter().enumerate(){
        let h=(r.relative_step*x[i].abs().max(1.0)).min((upper[i]-lower[i])*0.25);
        let left=x[i]-lower[i];let right=upper[i]-x[i];
        let (a,b,kind)=if left>=h&&right>=h{(-h,h,"central")}else if right>=left{(0.0,h.min(right),"forward_at_bound")}else{(-h.min(left),0.0,"backward_at_bound")};
        parameters.push(Parameter{solver_index:i,label:names[i].clone(),value:x[i],bounds:[lower[i],upper[i]],
            at_lower:left<=r.active_margin_mm,at_upper:right<=r.active_margin_mm,differencing:kind});
        if !nominal.locally_satisfied{valid.fill(false);continue}
        let probe=|offset:f64|->Result<(f64,Vec<Quantity>),String>{
            let mut y=x.to_vec();y[i]=(x[i]+offset).clamp(lower[i],upper[i]);
            Ok((y[i],quantities(s,&prepared,&y)?))
        };
        let data=(||->Result<_,String>{Ok((probe(a)?,probe(b)?,probe(a*0.5)?,probe(b*0.5)?))})();
        let Ok(((xa,qa),(xb,qb),(xc,qc),(xd,qd)))=data else{valid.fill(false);continue};
        if xb<=xa||xd<=xc||[qa.len(),qb.len(),qc.len(),qd.len()].iter().any(|n|*n!=q.len()){
            valid.fill(false);continue
        }
        for k in 0..q.len(){
            let c=(qb[k].value-qa[k].value)/(xb-xa);let f=(qd[k].value-qc[k].value)/(xd-xc);
            coarse[k][j]=c;fine[k][j]=f;
            if !c.is_finite()||!f.is_finite()||(c-f).abs()>r.derivative_absolute_tolerance+r.derivative_relative_tolerance*c.abs().max(f.abs()){
                valid[k]=false;
            }
        }
    }
    let mut rows=Vec::new();
    for (i,v) in q.into_iter().enumerate(){
        let state=if v.equality{if v.value.abs()>s.residual_mm{"violated_equality"}else{"equality"}}
            else if v.value< -s.residual_mm{"violated_inequality"}else if v.value<=r.active_margin_mm{"near_active_inequality"}else{"slack_inequality"};
        let reliable=nominal.locally_satisfied&&valid[i];
        rows.push(Row{contact_id:v.contact_id,a:v.a,b:v.b,component:v.component,equality:v.equality,signed_quantity_mm:v.value,state,
            derivative:reliable.then(||fine[i].clone()),derivative_status:if !nominal.locally_satisfied{"nominal_unresolved"}else if reliable{"two_scale_consistent"}else{"unstable_or_unavailable"}});
    }
    let active=|v:&Row|v.equality||v.state!="slack_inequality";
    let rank=|eq:bool,exclude:Option<&str>|->Result<usize,String>{
        let a:Vec<_>=rows.iter().filter(|v|active(v)&&(!eq||v.equality)&&exclude!=Some(v.contact_id.as_str()))
            .filter_map(|v|v.derivative.clone()).collect();
        crate::mobility::rank(&a)
    };
    let eq_rank=rank(true,None)?;let combined=rank(false,None)?;
    let eq_complete=nominal.locally_satisfied&&rows.iter().filter(|v|v.equality).all(|v|v.derivative.is_some());
    let active_complete=nominal.locally_satisfied&&rows.iter().filter(|v|active(v)).all(|v|v.derivative.is_some());
    let mut contacts=Vec::new();
    for m in &s.mates{
        let count=rows.iter().filter(|v|v.contact_id==m.id&&active(v)&&v.derivative.is_some()).count();
        contacts.push(ContactRank{contact_id:m.id.clone(),reliable_active_rows:count,
            rank_loss_if_rows_removed:combined.saturating_sub(rank(false,Some(&m.id))?)});
    }
    Ok(Diagnostic{document_key:s.document_key.clone(),basis:"Local finite-pose parameter chart. Signed gaps, zero-limit vector equalities and active inequality margins differentiated at one locally satisfied solution using two step scales within the box. Fixed parameters excluded; free parameter boundary flags retained. Reliable row ranks and row removal rank losses are not physical DOF, global redundancy or removable-mate proof; sliding and finite bounds may restrict motion.",
        nominal_locally_satisfied:nominal.locally_satisfied,nominal_max_residual_mm:nominal.solver.max_abs_residual,
        parameters,rows,reliable_equality_rank:eq_rank,reliable_equality_and_active_inequality_rank:combined,
        equality_rows_complete:eq_complete,active_rows_complete:active_complete,
        free_parameters_minus_equality_rank:eq_complete.then(||free.len().saturating_sub(eq_rank)),contacts})
}
