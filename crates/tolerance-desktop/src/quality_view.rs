//! Process outcome accounting and conditional measurement statistics.
use eframe::egui::{self,Color32,Pos2,Rect,Stroke,Vec2};
use serde_json::Value;
fn num(v:&Value)->String{v.as_f64().map(|v|format!("{v:.6}")).unwrap_or_else(||"—".into())}
fn count(v:&Value)->u64{v.as_u64().unwrap_or(0)}
pub fn summary(ui:&mut egui::Ui,report:&Value){
    let q=&report["quality"];let n=count(&q["records"]);
    if n==0{return}
    let p=count(&q["verified_pass"]);let f=count(&q["verified_functional_reject"])+count(&q["radial_size_reject"]);let u=count(&q["unknown"]);
    ui.heading("Joint nonlinear process scenario");
    let (r,paint)=ui.allocate_painter(Vec2::new(ui.available_width().max(140.),20.),egui::Sense::hover());
    let mut x=r.rect.left();
    for (value,color) in [(p,Color32::from_rgb(59,170,117)),(f,Color32::from_rgb(205,87,74)),(u,Color32::from_rgb(157,148,120))]{
        let w=r.rect.width()*value as f32/n as f32;
        if w>0.{paint.rect_filled(Rect::from_min_size(Pos2::new(x,r.rect.top()),Vec2::new(w,r.rect.height())),0.,color);}
        x+=w;
    }
    ui.horizontal_wrapped(|ui|{
        ui.colored_label(Color32::LIGHT_GREEN,format!("Passed {p}"));
        ui.colored_label(Color32::LIGHT_RED,format!("Workflow rejects {f}"));
        ui.colored_label(Color32::YELLOW,format!("Unknown {u}"));
    });
    ui.label(format!("All-record pass fraction bounds: {}",q["joint_pass_fraction_bounds"]));
    ui.label(format!("Workflow rejection PPM bounds: {}",q["workflow_rejection_ppm_bounds"]));
    if !q["gaussian_wilson_95"].is_null(){ui.label(format!("Gaussian sampling Wilson 95%: {}",q["gaussian_wilson_95"]));}
    ui.small("Workflow scenario only; unknowns are not rejects. Local pose verification is not a global assembly feasibility certificate.");
    ui.collapsing("Outcome details",|ui|{
        for k in ["verified_functional_reject","radial_size_reject","out_of_domain","nonphysical_size_unknown","local_pose_unverified","evaluation_error"]{
            ui.label(format!("{k}: {}",q[k]));
        }
        ui.label(format!("Source: {}",report["process"]["source"]));
        ui.label(format!("Method: {} · seed: {}",report["process"]["method"],report["process"]["seed"]));
    });
}
pub fn measurement(ui:&mut egui::Ui,report:&Value,index:usize,item:&Value){
    if item.get("measured_records").is_none(){return}
    ui.heading(format!("Functional measurement {}",item["id"]));
    ui.horizontal_wrapped(|ui|{
        ui.label(format!("Measured records: {}",item["measured_records"]));
        ui.label(format!("Mean: {} mm",num(&item["mean_mm"])));
        ui.label(format!("Sample σ: {} mm",num(&item["sample_sigma_mm"])));
    });
    if let Some(c)=item.get("capability").filter(|v|!v.is_null()){
        ui.label(format!("Descriptive Cp: {} · Cpk: {}",num(&c["cp"]),num(&c["cpk"])));
        ui.small("Complete measured sample indices; no validated stable-process or distribution claim.");
    }else{ui.small("Cp/Cpk suppressed (incomplete measurement coverage, too few samples, or zero variance).");}
    if let Some(trace)=report["record_trace"].as_array(){
        let values:Vec<_>=trace.iter().filter_map(|r|r["functional_values_mm"].get(index).and_then(Value::as_f64)).filter(|v|v.is_finite()).collect();
        if !values.is_empty(){
            let lo=values.iter().copied().fold(f64::INFINITY,f64::min);let hi=values.iter().copied().fold(f64::NEG_INFINITY,f64::max);
            let limits=[item["limits_mm"][0].as_f64(),item["limits_mm"][1].as_f64()];
            let origin=lo.min(limits[0].unwrap_or(lo));let end=hi.max(limits[1].unwrap_or(hi));
            let span=(end-origin).max(1e-12);
            if span.is_finite(){
                let mut bins=[0usize;16];for &v in &values{let i=(((v-origin)/span*16.).floor() as usize).min(15);bins[i]+=1;}
                let max=bins.iter().copied().max().unwrap_or(1).max(1);
                let (r,p)=ui.allocate_painter(Vec2::new(ui.available_width().max(160.),140.),egui::Sense::hover());
                let rect=r.rect.shrink2(Vec2::new(8.,12.));let width=rect.width()/16.;
                for (i,k) in bins.iter().enumerate(){
                    let h=rect.height()*(*k as f32/max as f32);
                    p.rect_filled(Rect::from_min_max(Pos2::new(rect.left()+i as f32*width+1.,rect.bottom()-h),
                        Pos2::new(rect.left()+(i+1) as f32*width-1.,rect.bottom())),1.,Color32::from_rgb(97,157,218));
                }
                for limit in limits.into_iter().flatten(){let x=rect.left()+((limit-origin)/span).clamp(0.,1.) as f32*rect.width();
                    p.line_segment([Pos2::new(x,rect.top()),Pos2::new(x,rect.bottom())],Stroke::new(1.7,Color32::LIGHT_RED));}
                ui.small(format!("Observed subset histogram · range {:.6}–{:.6} mm · red: explicit limits",origin,end));
            }
        }
    }
    if let Some(c)=item.get("covariance_attribution").filter(|v|!v.is_null()){
        ui.collapsing("Local signed covariance attribution",|ui|{
            ui.label(format!("Linearized variance: {} mm² · observed sample variance: {} mm²",num(&c["linearized"]["linearized_variance"]),num(&c["observed_sample_variance_mm2"])));
            ui.small("Signed cross-term allocation of the local linear approximation. Negative shares can represent compensation. Not exact nonlinear variance or independent causal contribution.");
            if let Some(ids)=c["variable_ids"].as_array(){egui::Grid::new("signed_attribution").striped(true).show(ui,|ui|{
                ui.strong("Variable");ui.strong("Signed term (mm²)");ui.strong("Signed share");ui.end_row();
                for (i,id) in ids.iter().enumerate(){
                    ui.label(id.as_str().unwrap_or("—"));ui.label(c["linearized"]["signed_variance_terms"].get(i).map(num).unwrap_or_else(||"—".into()));
                    ui.label(c["linearized"]["signed_shares"].get(i).and_then(Value::as_f64).map(|v|format!("{:.2}%",v*100.)).unwrap_or_else(||"—".into()));ui.end_row();
                }
            });}
        });
    }else{ui.small("Signed covariance attribution requires complete measured records and verified local differences for all variables.");}
    ui.collapsing("Variable associations and local sensitivity",|ui|{
        ui.small("Pearson association is not causal sensitivity or variance contribution. Central differences require verified poses on both sides.");
        if let Some(a)=item["associations"].as_array(){
            egui::Grid::new("nonlinear_quality_associations").striped(true).show(ui,|ui|{
                ui.strong("Variable");ui.strong("Pearson r");ui.strong("Local mm/unit");ui.end_row();
                for v in a{
                    let id=v["variable_id"].as_str().unwrap_or("");
                    let d=report["local_sensitivity"].as_array().and_then(|r|r.iter().find(|q|q["variable_id"].as_str()==Some(id)))
                        .and_then(|r|r["central_difference_mm_per_unit"].get(index)).map(num).unwrap_or_else(||"—".into());
                    ui.label(id);ui.label(num(&v["pearson_on_measured_subset"]));ui.label(d);ui.end_row();
                }
            });
        }
    });
}
