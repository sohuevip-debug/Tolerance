use std::{env,fs};
mod drafton_run;
use tolerance_core::{analyze, Deviation, DimensionTerm, EvidenceSource, Stackup};

fn usage() -> &'static str {
    "Usage: tolerance --brep <exchange.json> [--approve-parametric <review.json> | --parametric-profile <scenario.json> | --group-profile <scenario.json> | --parametric-contact <request.json> | --parametric-semantic-features <request.json> | --parametric-semantic-feedback <request.json> <feedback.json> | --parametric-semantic-rank <request.json> <model.json> | --parametric-auto-model <request.json> <model.json> | --parametric-review-packet <request.json> <model.json> | --parametric-review-round <request.json> <model.json> | --parametric-workflow <request.json> <model.json> | --parametric-knowledge <request.json> | --parametric-datum-targets <request.json> <model.json> | --parametric-review-model <request.json> <model.json> <review.json> | --parametric-constraints <scenario.json> | --parametric-pose <scenario.json> | --parametric-pose-diagnostic <request.json> | --parametric-propagation <scenario.json> | --parametric-joint-gdt <request.json> | --parametric-joint-gdt-policy <request.json> | --parametric-joint-pattern <cylinders.json> <request.json> | --parametric-gdt-spec-options <request.json> | --parametric-gdt-process-options <cylinders.json> <request.json> | --parametric-gdt-process-plan <request.json> | --parametric-gdt-observation-intake <request.json> | --parametric-extremes <request.json> | --parametric-replay <request.json> | --parametric-chain-graph <scenario.json> | --parametric-targets <request.json> | --parametric-edit-scenario <request.json> | --parametric-sensitivity <scenario.json> | --parametric-joint-sensitivity <request.json> | --parametric-contribution <scenario.json> | --parametric-quality <scenario.json> | --parametric-process-uncertainty <request.json> | --parametric-risk <scenario.json> | --parametric-allocate <scenario.json> | --parametric-route-allocation <scenario.json> | --parametric-continuous-allocation <scenario.json> | --parametric-allocation-advice <scenario.json> | --parametric-allocation-compare <request.json> | --parametric-tradeoffs <request.json> | --parametric-allocation-review <request.json> | --axial <scenario.json> | --radial <scenario.json> | --contacts <trim.json> | --fits <cylinder-trim.json> | --propose <trim.json> <target.json> | --dof <scenario.json> <trim.json> <cylinders.json> | --constraint-audit <trim.json> <cylinders.json> <scenario.json> | --floating-envelope <trim.json> <cylinders.json> <scenario.json> | --floating-case-qualification <trim.json> <cylinders.json> <request.json> | --floating-case-process-options <trim.json> <cylinders.json> <request.json> | --floating-case-sensitivity <trim.json> <cylinders.json> <request.json> | --floating-observed-route-options <trim.json> <cylinders.json> <request.json> | --floating-observed-cover <trim.json> <cylinders.json> <request.json> | --floating-case-coalitions <trim.json> <cylinders.json> <request.json> | --floating-case-interactions <trim.json> <cylinders.json> <request.json> | --floating-joint-allocation-rebuild <trim.json> <cylinders.json> <request.json> | --floating-joint-allocation-review <trim.json> <cylinders.json> <request.json> | --floating-joint-allocation <trim.json> <cylinders.json> <request.json> | --floating-box-expansion <trim.json> <cylinders.json> <request.json> | --floating-highdimensional <trim.json> <cylinders.json> <request.json> | --floating-adaptive-projection <trim.json> <cylinders.json> <request.json> | --floating-joint-projection <trim.json> <cylinders.json> <request.json> | --floating-manufacturing-projection <trim.json> <cylinders.json> <request.json> | --floating-target-conflicts <trim.json> <cylinders.json> <request.json> | --floating-datum-diagnostics <trim.json> <cylinders.json> <request.json> | --semantic-features <trim.json> <cylinders.json> <reference-mm> | --draft-model <trim.json> <cylinders.json> <request.json> <model.json> <catalog.json> <context.json> | --draft-radial <trim.json> <cylinders.json> <request.json> <model.json> <diameter-catalogs.json> <context.json> | --approved-radial <cylinders.json> <diameter-catalogs.json> <context.json> <approval.json> | --joint-fit <trim.json> <cylinders.json> <scenario.json> | --optimize-joint-fit <trim.json> <cylinders.json> <scenario.json> <policy.json> | --draft-spatial <trim.json> <cylinders.json> <request.json> | --auto-model <trim.json> <cylinders.json> <request.json> <model.json> <catalog.json> <diameter-catalogs.json> <context.json> | --discover-targets <trim.json> <cylinders.json> <model.json> <policy.json> | --shared-stackup <trim.json> <catalog.json> <context.json> <scenario.json> | --optimize-shared <trim.json> <catalog.json> <context.json> <scenario.json> <policy.json> | --semantic-rank <trim.json> <cylinders.json> <model.json> | --suggest-tolerances <trim.json> <target.json> <catalog.json> <context.json> | --approved-stackup <trim.json> <target.json> <catalog.json> <context.json> <approval.json> | --sdt <scenario.json> | --optimize-sdt <scenario.json> <policy.json> | --datum-candidates <trim.json> <cylinders.json> | --constraint-system <scenario.json> <trim.json> <cylinders.json> | --mate-sdt <scenario.json> <trim.json> <cylinders.json> | --gdt <scenario.json> | --pattern-position <cylinders.json> <scenario.json> | --position-sdt <scenario.json> | --datum-321 <scenario.json> | --finite-position <scenario.json> | --translation-contact <scenario.json> <trim.json> <cylinders.json> | --rigid-contact <scenario.json> <trim.json> <cylinders.json> | --rigid-quality <trim.json> <cylinders.json> <scenario.json> | --optimize-rigid <trim.json> <cylinders.json> <scenario.json>] | tolerance --form <scenario.json> | tolerance --parametric-semantic-dataset <merge.json> | --parametric-semantic-train <dataset.json> | --semantic-train <dataset.json> | tolerance --inspect-export <exchange.json> <trim.json> [cylinders.json] | tolerance --drafton-step <drafton-exe> <step-file> <new-output-dir> <revision-key> | tolerance --drafton-step-full <drafton-exe> <step-file> <new-output-dir> <revision-key> | tolerance --drafton-step-display <drafton-exe> <step-file> <new-output-dir> <revision-key> | tolerance --drafton-interference <drafton-exe> <step-file> <new-output-dir> <request.json> | tolerance --prepare-interference <rigid-report.json> <threshold-mm3> <max-pairs> | tolerance --example | tolerance --csv <path> [--limits <lower_mm> <upper_mm>]\nCSV format: id,nominal_mm,lower_deviation_mm,upper_deviation_mm,sensitivity[,normal_sigma_mm]\nAll values must be in mm. Missing process sigma disables probabilistic output.\n"
}
fn read_csv(path: &str, limits: Option<(f64,f64)>) -> Result<Stackup,String> {
    let data=fs::read_to_string(path).map_err(|e|e.to_string())?;
    let mut terms=Vec::new();
    for (i,line) in data.lines().enumerate() {
        let trimmed=line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') || trimmed.starts_with("id,") { continue; }
        let fields:Vec<_>=trimmed.split(',').map(str::trim).collect();
        if fields.len()!=5 && fields.len()!=6 { return Err(format!("line {}: expected 5 or 6 columns",i+1)); }
        let f=|j:usize| -> Result<f64,String> {fields[j].parse::<f64>().map_err(|_|format!("line {}: invalid number at column {}",i+1,j+1))};
        let sigma=if fields.len()==6 && !fields[5].is_empty() {Some(f(5)?)} else {None};
        terms.push(DimensionTerm{
            id:fields[0].to_string(),nominal_mm:f(1)?,
            deviation:Deviation{lower_mm:f(2)?,upper_mm:f(3)?},
            sensitivity:f(4)?, evidence:EvidenceSource::UserConfirmed,
            independent_normal_sigma_mm:sigma,
        });
    }
    Ok(Stackup{id:path.to_string(),terms,acceptance_limits_mm:limits})
}
fn example()->Stackup{
    let t=|id:&str,n:f64,half:f64,sign:f64| DimensionTerm{
        id:id.into(),nominal_mm:n,sensitivity:sign,
        deviation:Deviation::symmetric(half).expect("valid built-in example"),
        evidence:EvidenceSource::StandardAssumption,
        independent_normal_sigma_mm:Some(half/3.0),
    };
    Stackup{id:"example-gap".into(),acceptance_limits_mm:Some((0.0,1.0)),
        terms:vec![t("L",100.0,0.1,1.0),t("A",30.0,0.05,-1.0),
                   t("B",40.0,0.08,-1.0),t("C",29.5,0.05,-1.0)]}
}
fn brep_mode(args:&[String])->Result<(),String>{
    use tolerance_assembly::{axial,relations,contact,proposal,radial,fit,mobility,semantic,catalog,approval,spatial,mate_sdt,datum_candidates,gdt};
    use tolerance_drafton_bridge::exchange::Exchange;
    let read=|p:&str|fs::read_to_string(p).map_err(|e|e.to_string());
    let raw:Exchange=serde_json::from_str(&read(&args[1])?).map_err(|e|e.to_string())?;
    if args.len()==5 && args[2]=="--parametric-semantic-feedback" {
        let r:tolerance_assembly::parametric_semantic::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let f:tolerance_assembly::parametric_semantic_feedback::Feedback=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let archive=tolerance_assembly::parametric_semantic_feedback::capture(&raw,&r,&f)?;
        println!("{}",serde_json::to_string_pretty(&archive).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-semantic-features" {
        let r:tolerance_assembly::parametric_semantic::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_semantic::features(&raw,&r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==6 && args[2]=="--parametric-review-model" {
        let r:tolerance_assembly::parametric_model_draft::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let m:tolerance_assembly::parametric_semantic::Model=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let review:tolerance_assembly::parametric_model_review::Review=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_model_review::approve(&raw,&r,&m,&review)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==5 && args[2]=="--parametric-datum-targets" {
        let r:tolerance_assembly::parametric_datum_targets::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let m:tolerance_assembly::parametric_semantic::Model=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_datum_targets::build(&raw,&r,&m)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-knowledge" {
        let r:tolerance_assembly::parametric_knowledge::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_knowledge::suggest(&raw,&r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==5 && args[2]=="--parametric-review-packet" {
        let request:tolerance_assembly::parametric_review_round::Prepare=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let model:tolerance_assembly::parametric_semantic::Model=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_review_round::prepare(&raw,&request,&model)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==5 && args[2]=="--parametric-workflow" {
        let request:tolerance_assembly::parametric_workflow::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let model:tolerance_assembly::parametric_semantic::Model=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_workflow::evaluate(&raw,request,&model)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==5 && args[2]=="--parametric-review-round" {
        let request:tolerance_assembly::parametric_review_round::Capture=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let model:tolerance_assembly::parametric_semantic::Model=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_review_round::capture(&raw,&request,&model)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==5 && args[2]=="--parametric-auto-model" {
        let r:tolerance_assembly::parametric_model_draft::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let m:tolerance_assembly::parametric_semantic::Model=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_model_draft::build(&raw,&r,&m)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==5 && args[2]=="--parametric-semantic-rank" {
        let r:tolerance_assembly::parametric_semantic::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let m:tolerance_assembly::parametric_semantic::Model=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_semantic::rank(&raw,&r,&m)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--approve-parametric" {
        let review:tolerance_drafton_bridge::parametric_candidate::ReviewBatch=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let approved=tolerance_drafton_bridge::parametric_candidate::approve(&raw,&review)?;
        println!("{}",serde_json::to_string_pretty(&approved).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-allocation-review" {
        let request:tolerance_assembly::parametric_allocation_review::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_allocation_review::evaluate(&raw,request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-tradeoffs" {
        let request:tolerance_assembly::parametric_tradeoffs::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_tradeoffs::evaluate(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-allocation-compare" {
        let request:tolerance_assembly::parametric_allocation_compare::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_allocation_compare::evaluate(&raw,request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-allocation-advice" {
        let r:tolerance_assembly::parametric_allocation::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_allocation_advice::evaluate(&raw,&r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-route-allocation" {
        let r:tolerance_assembly::parametric_route_allocation::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_route_allocation::optimize(&raw,&r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-continuous-allocation" {
        let r:tolerance_assembly::parametric_continuous_allocation::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_continuous_allocation::optimize(&raw,&r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-allocate" {
        let r:tolerance_assembly::parametric_allocation::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_allocation::optimize(&raw,&r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-risk" {
        let r:tolerance_assembly::parametric_risk::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_risk::evaluate(&raw,&r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-process-uncertainty" {
        let request:tolerance_assembly::parametric_process_uncertainty::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_process_uncertainty::evaluate(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-quality" {
        let scenario:tolerance_assembly::parametric_quality::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_quality::evaluate(&raw,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-contribution" {
        let r:tolerance_assembly::parametric_contribution::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_contribution::evaluate(&raw,&r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-joint-sensitivity" {
        let request:tolerance_assembly::parametric_joint_sensitivity::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_joint_sensitivity::evaluate(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-sensitivity" {
        let scenario:tolerance_assembly::parametric_sensitivity::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_sensitivity::evaluate(&raw,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-edit-scenario" {
        let r:tolerance_assembly::parametric_scenario_edit::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_scenario_edit::apply(&raw,r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-chain-graph" {
        let scenario:tolerance_assembly::parametric_propagation::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_chain_graph::analyze(&raw,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-targets" {
        let r:tolerance_assembly::parametric_measurement::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_measurement::build(&raw,&r)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-replay" {
        let request:tolerance_assembly::parametric_replay::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_replay::evaluate(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-extremes" {
        let request:tolerance_assembly::parametric_extremes::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_extremes::evaluate(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-joint-gdt" {
        let request:tolerance_assembly::parametric_joint_gdt::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_joint_gdt::evaluate(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-gdt-observation-intake" {
        let request:tolerance_assembly::parametric_gdt_observation_intake::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_gdt_observation_intake::prepare(&raw,request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-gdt-process-plan" {
        let request:tolerance_assembly::parametric_gdt_process_plan::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_gdt_process_plan::plan(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==5 && args[2]=="--parametric-gdt-process-options" {
        let cylinders:tolerance_assembly::fit::CylinderTrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::parametric_gdt_process_options::Request=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_gdt_process_options::evaluate(&raw,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-gdt-spec-options" {
        let request:tolerance_assembly::parametric_gdt_spec_options::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_gdt_spec_options::evaluate(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==5 && args[2]=="--parametric-joint-pattern" {
        let cylinders:tolerance_assembly::fit::CylinderTrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::parametric_joint_pattern::Request=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_joint_pattern::evaluate(&raw,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-joint-gdt-policy" {
        let request:tolerance_assembly::parametric_joint_gdt_policy::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_joint_gdt_policy::evaluate(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-propagation" {
        let scenario:tolerance_assembly::parametric_propagation::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_propagation::evaluate(&raw,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-pose-diagnostic" {
        let request:tolerance_assembly::parametric_pose::diagnostic::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_pose::diagnostic::analyze(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-pose" {
        let scenario:tolerance_assembly::parametric_pose::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_pose::evaluate(&raw,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-constraints" {
        let scenario:tolerance_assembly::parametric_constraints::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_constraints::evaluate(&raw,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-contact" {
        let request:tolerance_assembly::parametric_contact::Request=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_contact::discover(&raw,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--group-profile" {
        let scenario:tolerance_assembly::group_profile::GroupScenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::group_profile::evaluate(&raw,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==4 && args[2]=="--parametric-profile" {
        let scenario:tolerance_assembly::parametric_profile::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_profile::evaluate(&raw,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    let scene=raw.validate().map_err(|e|format!("{e:?}"))?;
    if scene.faces.is_empty(){return Err(format!("no verified analytic faces: {:?}",scene.diagnostics))}
    eprintln!("Verified analytic faces: {}; diagnostics: {:?}",scene.faces.len(),scene.diagnostics);
    if args.len()==2 {
        let report=relations::discover(&scene,relations::SearchOptions::default()).map_err(|e|e.to_string())?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==4 && args[2]=="--datum-321" {
        let scenario:tolerance_assembly::datum_321::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::datum_321::evaluate(&scene,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--optimize-rigid" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let scenario:tolerance_assembly::rigid_optimization::Scenario=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::rigid_optimization::evaluate(&scene,&planes,&cylinders,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--rigid-quality" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let scenario:tolerance_assembly::rigid_quality::Scenario=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::rigid_quality::evaluate(&scene,&planes,&cylinders,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--rigid-contact" {
        let scenario:tolerance_assembly::rigid_contact::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::rigid_contact::evaluate(&scene,&planes,&cylinders,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--translation-contact" {
        let scenario:tolerance_assembly::translation_contact::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::translation_contact::evaluate(&scene,&planes,&cylinders,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==4 && args[2]=="--finite-position" {
        let scenario:tolerance_assembly::finite_position::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::finite_position::evaluate(&scene,scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==4 && args[2]=="--position-sdt" {
        let scenario:tolerance_assembly::position_sdt::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::position_sdt::evaluate(&scene,scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==5 && args[2]=="--pattern-position" {
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let scenario:tolerance_assembly::pattern_position::Scenario=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::pattern_position::evaluate(&scene,&cylinders,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==4 && args[2]=="--gdt" {
        let scenario:gdt::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=gdt::evaluate(&scene,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==5 && args[2]=="--datum-candidates" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=datum_candidates::discover(&scene,&planes,&cylinders)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-joint-allocation-rebuild" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_joint_allocation_rebuild::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_joint_allocation_rebuild::evaluate(&scene,&planes,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-joint-allocation-review" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_joint_allocation_review::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_joint_allocation_review::evaluate(&scene,&planes,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-joint-allocation" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_joint_allocation::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate_with_joint_allocation(&scene,&planes,&cylinders,&request.scenario,&request.qualification,&request.allocation)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-box-expansion" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_box_expansion::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate_with_box_expansion(&scene,&planes,&cylinders,&request.scenario,&request.qualification,&request.box_expansion)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-highdimensional" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_highdimensional::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate_with_highdimensional(&scene,&planes,&cylinders,&request.scenario,&request.qualification,&request.highdimensional)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-adaptive-projection" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_adaptive_projection::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate_with_adaptive_projection(&scene,&planes,&cylinders,&request.scenario,&request.qualification,&request.adaptive_projection)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-joint-projection" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_joint_projection::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate_with_joint_projection(&scene,&planes,&cylinders,&request.scenario,&request.qualification,&request.joint_projection)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-manufacturing-projection" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_manufacturing_projection::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate_with_manufacturing_projection(&scene,&planes,&cylinders,&request.scenario,&request.qualification,&request.projection)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-target-conflicts" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_target_conflicts::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate_with_target_conflicts(&scene,&planes,&cylinders,&request.scenario,&request.qualification,&request.diagnostic)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-datum-diagnostics" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_datum_diagnostics::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate_with_diagnostics(&scene,&planes,&cylinders,&request.scenario,Some(&request.qualification),Some(&request.diagnostic))?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-observed-route-options" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_observed_route_options::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_observed_route_options::evaluate(&scene,&planes,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-observed-cover" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_observed_cover::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_observed_cover::evaluate(&scene,&planes,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-case-coalitions" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_case_coalitions::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_case_coalitions::evaluate(&scene,&planes,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-case-interactions" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_case_interactions::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_case_interactions::evaluate(&scene,&planes,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-case-sensitivity" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_case_sensitivity::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_case_sensitivity::evaluate(&scene,&planes,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-case-process-options" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_case_process_options::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_case_process_options::evaluate(&scene,&planes,&cylinders,&request)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-case-qualification" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let request:tolerance_assembly::floating_case_qualification::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate_with_cases(&scene,&planes,&cylinders,&request.scenario,Some(&request.qualification))?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--floating-envelope" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let scenario:tolerance_assembly::floating_envelope::Scenario=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::floating_envelope::evaluate(&scene,&planes,&cylinders,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--constraint-audit" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let scenario:mobility::MobilityScenario=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::constraint_audit::evaluate(&scene,&planes,&cylinders,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && (args[2]=="--constraint-system" || args[2]=="--mate-sdt") {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        if args[2]=="--constraint-system" {
            let scenario:mobility::MobilityScenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
            let report=mobility::system(&scene,&planes,&cylinders,&scenario)?;
            println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        } else {
            let scenario:mate_sdt::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
            let report=mate_sdt::evaluate(&scene,&planes,&cylinders,scenario)?;
            println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        }
    } else if args.len()==5 && args[2]=="--optimize-sdt" {
        let scenario:spatial::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let policy:tolerance_core::multi_allocation::Policy=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::spatial_allocation::optimize(&scene,scenario,&policy)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==4 && args[2]=="--sdt" {
        let scenario:spatial::Scenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=spatial::evaluate(&scene,&scenario)?;
        println!("{}",serde_json::to_string_pretty(&serde_json::json!({"document_key":scenario.document_key,"reviewer":scenario.reviewer,"bindings":scenario.bindings,"support":"analytic_support_membership_only","analysis":report})).map_err(|e|e.to_string())?);
    } else if args.len()==9 && args[2]=="--draft-radial" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let req:tolerance_assembly::radial_draft::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let model:semantic::LinearRanker=serde_json::from_str(&read(&args[6])?).map_err(|e|e.to_string())?;
        let rules:tolerance_assembly::radial_draft::DiameterCatalogs=serde_json::from_str(&read(&args[7])?).map_err(|e|e.to_string())?;
        let ctx:catalog::Context=serde_json::from_str(&read(&args[8])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::radial_draft::draft(&scene,&planes,&cylinders,&req,&model,&rules,&ctx)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==7 && args[2]=="--approved-radial" {
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let rules:tolerance_assembly::radial_draft::DiameterCatalogs=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let ctx:catalog::Context=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let approved:tolerance_assembly::radial_draft::Approval=serde_json::from_str(&read(&args[6])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::radial_draft::evaluate(&scene,&cylinders,&rules,&ctx,&approved)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if (args.len()==6 && args[2]=="--joint-fit")||(args.len()==7 && args[2]=="--optimize-joint-fit") {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let scenario:tolerance_assembly::joint_fit::Scenario=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let policy:Option<tolerance_core::multi_allocation::Policy>=if args.len()==7{
            Some(serde_json::from_str(&read(&args[6])?).map_err(|e|e.to_string())?)
        }else{None};
        let report=tolerance_assembly::joint_fit::evaluate(&scene,&planes,&cylinders,&scenario,policy.as_ref())?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && args[2]=="--draft-spatial" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let req:tolerance_assembly::spatial_draft::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::spatial_draft::build(&scene,&planes,&cylinders,&req)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==10 && args[2]=="--auto-model" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let req:tolerance_assembly::auto_model::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let model:semantic::LinearRanker=serde_json::from_str(&read(&args[6])?).map_err(|e|e.to_string())?;
        let rules:catalog::Catalog=serde_json::from_str(&read(&args[7])?).map_err(|e|e.to_string())?;
        let diameters:tolerance_assembly::radial_draft::DiameterCatalogs=serde_json::from_str(&read(&args[8])?).map_err(|e|e.to_string())?;
        let ctx:catalog::Context=serde_json::from_str(&read(&args[9])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::auto_model::build(&scene,&planes,&cylinders,req,&model,&rules,&diameters,&ctx)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==7 && args[2]=="--discover-targets" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let model:semantic::LinearRanker=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let policy:tolerance_assembly::functional_targets::Policy=serde_json::from_str(&read(&args[6])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::functional_targets::discover(&scene,&planes,&cylinders,&model,&policy)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if (args.len()==7 && args[2]=="--shared-stackup")||(args.len()==8 && args[2]=="--optimize-shared") {
        let trim:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let rules:catalog::Catalog=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let ctx:catalog::Context=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let scenario:tolerance_assembly::shared_stackup::Scenario=serde_json::from_str(&read(&args[6])?).map_err(|e|e.to_string())?;
        let policy:Option<tolerance_core::multi_allocation::Policy>=if args.len()==8{
            Some(serde_json::from_str(&read(&args[7])?).map_err(|e|e.to_string())?)
        }else{None};
        let report=tolerance_assembly::shared_stackup::evaluate(&scene,&trim,&rules,&ctx,&scenario,policy.as_ref())?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==9 && args[2]=="--draft-model" {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let req:tolerance_assembly::model_draft::Request=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let model:semantic::LinearRanker=serde_json::from_str(&read(&args[6])?).map_err(|e|e.to_string())?;
        let rules:catalog::Catalog=serde_json::from_str(&read(&args[7])?).map_err(|e|e.to_string())?;
        let ctx:catalog::Context=serde_json::from_str(&read(&args[8])?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::model_draft::build(&scene,&planes,&cylinders,&req,&model,&rules,&ctx)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==8 && args[2]=="--approved-stackup" {
        let trim:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let target:proposal::Target=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let rules:catalog::Catalog=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let ctx:catalog::Context=serde_json::from_str(&read(&args[6])?).map_err(|e|e.to_string())?;
        let approved:approval::Approval=serde_json::from_str(&read(&args[7])?).map_err(|e|e.to_string())?;
        let report=approval::evaluate(&scene,&trim,&target,&rules,&ctx,&approved)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==7 && args[2]=="--suggest-tolerances" {
        let trim:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let target:proposal::Target=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let rules:catalog::Catalog=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let ctx:catalog::Context=serde_json::from_str(&read(&args[6])?).map_err(|e|e.to_string())?;
        let report=catalog::suggest(&proposal::propose(&scene,&trim,&target)?,&rules,&ctx)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==6 && (args[2]=="--semantic-features" || args[2]=="--semantic-rank") {
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        if args[2]=="--semantic-features" {
            let length=args[5].parse::<f64>().map_err(|e|e.to_string())?;
            let batch=semantic::features(&scene,&planes,&cylinders,length)?;
            println!("{}",serde_json::to_string_pretty(&batch).map_err(|e|e.to_string())?);
        } else {
            let model:semantic::LinearRanker=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
            let batch=semantic::features(&scene,&planes,&cylinders,model.reference_length_mm)?;
            let report=semantic::rank(batch,&model)?;
            println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        }
    } else if args.len()==6 && args[2]=="--dof" {
        let s:mobility::MobilityScenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let planes:contact::TrimInput=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let cylinders:fit::CylinderTrimInput=serde_json::from_str(&read(&args[5])?).map_err(|e|e.to_string())?;
        let report=mobility::evaluate(&scene,&planes,&cylinders,&s)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==4 && args[2]=="--fits" {
        let input:fit::CylinderTrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=fit::discover(&scene,&input,fit::FitPolicy::default())?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==4 && args[2]=="--contacts" {
        let input:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let report=contact::discover(&scene,&input,contact::ContactPolicy::default())?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==5 && args[2]=="--propose" {
        let input:contact::TrimInput=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let target:proposal::Target=serde_json::from_str(&read(&args[4])?).map_err(|e|e.to_string())?;
        let report=proposal::propose(&scene,&input,&target)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
    } else if args.len()==4 && args[2]=="--radial" {
        let scenario:radial::RadialScenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let r=radial::evaluate(&scene,&scenario)?;
        println!("Nominal radial clearance [mm]: {:.6}",r.nominal_mm);
        println!("Worst case radial clearance [mm]: [{:.6}, {:.6}]",r.worst_min_mm,r.worst_max_mm);
        println!("Independent normal sigma [mm]: {:?}",r.independent_normal_sigma_mm);
        println!("Predicted yield under assumptions: {:?}",r.predicted_yield);
        println!("Worst case within limits: {:?}",r.worst_case_pass);
    } else if args.len()==4 && args[2]=="--axial" {
        let scenario:axial::AxialScenario=serde_json::from_str(&read(&args[3])?).map_err(|e|e.to_string())?;
        let result=axial::evaluate(&scene,&scenario)?;
        for (candidate,r) in result.chains {
            println!("Chain: {:?}",candidate.edge_ids);
            println!("Nominal [mm]: {:.6}",r.nominal_mm);
            println!("Worst case [mm]: [{:.6}, {:.6}]",r.worst_min_mm,r.worst_max_mm);
            match r.independent_normal_sigma_mm {
                Some(s)=>println!("Independent normal sigma [mm]: {:.6}",s),
                None=>println!("Statistics: not evaluated (missing process distribution)"),
            }
            if let Some(y)=r.predicted_yield {println!("Predicted yield under assumptions: {:.6}%",100.*y);}
            println!("Worst case within limits: {:?}",r.worst_case_pass);
        }
    } else {return Err(usage().into())}
    Ok(())
}
fn run()->Result<(),String>{
    let args:Vec<String>=env::args().skip(1).collect();
    if args.len()==5 && args[0]=="--drafton-interference" {
        return drafton_run::run_interference(&args[1],&args[2],&args[3],&args[4]);
    }
    if args.len()==4 && args[0]=="--prepare-interference" {
        let report:serde_json::Value=serde_json::from_str(&fs::read_to_string(&args[1]).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
        let request=drafton_run::prepare_interference(&report,args[2].parse::<f64>().map_err(|e|e.to_string())?,args[3].parse::<u64>().map_err(|e|e.to_string())?)?;
        println!("{}",serde_json::to_string_pretty(&request).map_err(|e|e.to_string())?);
        return Ok(());
    }
    if args.len()==2 && args[0]=="--form" {
        let scenario:tolerance_core::form::Scenario=serde_json::from_str(&fs::read_to_string(&args[1]).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
        let report=tolerance_core::form::evaluate(&scenario)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(());
    }
    if args.len()==2 && args[0]=="--parametric-semantic-dataset" {
        let d:tolerance_assembly::parametric_semantic_feedback::Merge=serde_json::from_str(&fs::read_to_string(&args[1]).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
        let manifest=tolerance_assembly::parametric_semantic_feedback::merge(&d)?;
        println!("{}",serde_json::to_string_pretty(&manifest).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==2 && args[0]=="--parametric-semantic-train" {
        let d:tolerance_assembly::parametric_semantic::Dataset=serde_json::from_str(&fs::read_to_string(&args[1]).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
        let report=tolerance_assembly::parametric_semantic::train(&d)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(())
    }
    if args.len()==2 && args[0]=="--semantic-train" {
        let raw:serde_json::Value=serde_json::from_str(&fs::read_to_string(&args[1]).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
        let report=if raw.get("schema").is_some(){
            let data:tolerance_assembly::training::ReviewedDataset=serde_json::from_value(raw).map_err(|e|e.to_string())?;
            tolerance_assembly::training::train_reviewed(&data)?
        }else{
            let data:tolerance_assembly::training::Dataset=serde_json::from_value(raw).map_err(|e|e.to_string())?;
            tolerance_assembly::training::train(&data)?
        };
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(());
    }
    if args.len()==4 && args[0]=="--inspect-export" {
        let report=drafton_run::inspect_full(args[1].as_ref(),args[2].as_ref(),Some(args[3].as_ref()),None)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(());
    }
    if args.len()==3 && args[0]=="--inspect-export" {
        let report=drafton_run::inspect(args[1].as_ref(),args[2].as_ref(),None)?;
        println!("{}",serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?);
        return Ok(());
    }
    if args.len()==5 && args[0]=="--drafton-step-display" {
        return drafton_run::run_export_display(&args[1],&args[2],&args[3],&args[4]);
    }
    if args.len()==5 && args[0]=="--drafton-step-full" {
        return drafton_run::run_export(&args[1],&args[2],&args[3],&args[4],true);
    }
    if args.len()==5 && args[0]=="--drafton-step" {
        return drafton_run::run(&args[1],&args[2],&args[3],&args[4]);
    }
    if args.len()>=2 && args[0]=="--brep" {return brep_mode(&args);}
    let model=if args==["--example"] {example()} else if args.len()>=2 && args[0]=="--csv" {
        let limits=if args.len()==5 && args[2]=="--limits" {
            Some((args[3].parse::<f64>().map_err(|e|e.to_string())?,
                  args[4].parse::<f64>().map_err(|e|e.to_string())?))
        } else if args.len()==2 {None}
        else {return Err(usage().into())};
        read_csv(&args[1],limits)?
    } else {return Err(usage().into())};
    let result=analyze(&model).map_err(|e|format!("{e:?}"))?;
    println!("Stackup: {}",model.id);
    println!("Nominal [mm]: {:.6}",result.nominal_mm);
    println!("Worst case [mm]: [{:.6}, {:.6}]",result.worst_min_mm,result.worst_max_mm);
    match result.independent_normal_sigma_mm {
        Some(s)=>println!("Independent normal sigma [mm]: {:.6}",s),
        None=>println!("Statistics: not evaluated (missing process distribution)"),
    }
    if let Some(p)=result.predicted_yield {println!("Predicted yield under assumptions: {:.6}%",p*100.0);}
    println!("Worst case within limits: {:?}",result.worst_case_pass);
    Ok(())
}
fn main(){
    if let Err(e)=run(){eprintln!("{e}");std::process::exit(2);}
}
