//! Invoke an explicitly supplied Drafton executable, not a new geometry parser.
use std::{fs,io::Write,path::Path,process::Command};
use serde_json::{json,Value};
use tolerance_assembly::{contact::{self,ContactPolicy,TrimInput},fit::{self,CylinderTrimInput,FitPolicy},datum_candidates};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,Exchange};
pub fn inspect(exchange:&Path,trim:&Path,expected_revision:Option<&str>)->Result<Value,String>{inspect_full(exchange,trim,None,expected_revision)}
pub fn inspect_full(exchange:&Path,trim:&Path,cylinders:Option<&Path>,expected_revision:Option<&str>)->Result<Value,String>{
    let raw:Exchange=serde_json::from_slice(&fs::read(exchange).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    if expected_revision.is_some_and(|r|r!=raw.document_key){return Err("exported revision mismatch".into())}
    let scene=raw.validate().map_err(|e|format!("{e:?}"))?;
    if scene.faces.is_empty(){return Err("no verified analytic faces".into())}
    let t:TrimInput=serde_json::from_slice(&fs::read(trim).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    let report=contact::discover(&scene,&t,ContactPolicy::default())?;
    if report.truncated{return Err("contact search truncated; no complete report".into())}
    let planes=scene.faces.iter().filter(|f|matches!(&f.surface,AnalyticSurface::Plane(_))).count();
    let supported=t.planar_patches.len()-report.skipped_unsupported;
    let mut result=json!({"document_key":scene.document_key,"producer":raw.producer,
        "occurrences_reported":raw.occurrences.len(),"verified_analytic_faces":scene.faces.len(),
        "verified_analytic_planes":planes,"usable_planar_trim_witnesses":supported,
        "analytic_planes_without_usable_trim":planes-supported,
        "diagnostics":scene.diagnostics,"contacts":report,
        "status":"verified_exchange_contract_and_planar_candidates_only",
        "cylindrical_native_trim":"not_exported","requires_engineering_confirmation":true});
    if let Some(path)=cylinders{
        let c:CylinderTrimInput=serde_json::from_slice(&fs::read(path).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
        let fits=fit::discover(&scene,&c,FitPolicy::default())?;
        if fits.truncated{return Err("fit search truncated; no complete report".into())}
        let count=scene.faces.iter().filter(|f|matches!(&f.surface,AnalyticSurface::Cylinder(_))).count();
        let supported=c.cylinders.len()-fits.skipped_unsupported;
        result["verified_analytic_cylinders"]=json!(count);
        result["usable_cylinder_trim_witnesses"]=json!(supported);
        result["analytic_cylinders_without_usable_trim"]=json!(count-supported);
        result["fits"]=json!(fits);
        result["datum_candidates"]=json!(datum_candidates::discover(&scene,&t,&c)?);
        result["cylindrical_native_trim"]=json!("provided_sidecar_validated_contract_only");
        result["status"]=json!("verified_exchange_contract_planar_and_cylindrical_candidates_only");
    }
    Ok(result)
}
pub fn run(exe:&str,step:&str,dir:&str,revision:&str)->Result<(),String>{run_export(exe,step,dir,revision,false)}
pub fn run_export(exe:&str,step:&str,dir:&str,revision:&str,full:bool)->Result<(),String>{
    if revision.trim().is_empty(){return Err("empty document revision".into())}
    let exe=fs::canonicalize(exe).map_err(|e|format!("Drafton executable: {e}"))?;
    let step=fs::canonicalize(step).map_err(|e|format!("STEP input: {e}"))?;
    if !exe.is_file()||!step.is_file(){return Err("expected executable and STEP regular files".into())}
    if !step.extension().and_then(|s|s.to_str()).is_some_and(|s|s.eq_ignore_ascii_case("step")||s.eq_ignore_ascii_case("stp")){
        return Err("expected .step or .stp input".into())
    }
    fs::create_dir(dir).map_err(|e|format!("output must be a new directory: {e}"))?;
    let dir=fs::canonicalize(dir).map_err(|e|e.to_string())?;
    let exchange=dir.join("exchange.json");let trim=dir.join("planar-trim.json");
    let cyl=dir.join("cylinder-trim.json");
    let mut command=Command::new(exe);
    command.arg("--tolerance-export").arg(step).arg(&exchange).arg(revision).arg(&trim);
    if full{command.arg(&cyl);}
    let status=command.status().map_err(|e|format!("Drafton could not start: {e}"))?;
    if !status.success(){return Err(format!("Drafton export failed: {status}; inspect {}",dir.display()))}
    let report=inspect_full(&exchange,&trim,full.then_some(cyl.as_path()),Some(revision))?;
    let report_path=dir.join("inspection.json");
    let mut f=fs::OpenOptions::new().write(true).create_new(true).open(&report_path).map_err(|e|e.to_string())?;
    f.write_all(serde_json::to_string_pretty(&report).map_err(|e|e.to_string())?.as_bytes()).map_err(|e|e.to_string())?;
    println!("{}",report_path.display());
    Ok(())
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn report_coverage_and_revision(){
        let root=Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        let e=root.join("assembly.exchange.json");let t=root.join("assembly.trim.json");
        let r=inspect(&e,&t,Some("synthetic-assembly-1")).unwrap();
        assert_eq!(r["verified_analytic_faces"],7);
        assert_eq!(r["usable_planar_trim_witnesses"],2);
        assert_eq!(r["analytic_planes_without_usable_trim"],2);
        assert!(inspect(&e,&t,Some("wrong")).is_err());
    }
    #[test]fn cylinder_coverage_and_fits(){
        let root=Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        let e=root.join("assembly.exchange.json");let t=root.join("assembly.trim.json");let c=root.join("assembly.cylinders.json");
        let r=inspect_full(&e,&t,Some(&c),Some("synthetic-assembly-1")).unwrap();
        assert_eq!(r["verified_analytic_cylinders"],3);
        assert_eq!(r["usable_cylinder_trim_witnesses"],3);
        assert_eq!(r["fits"]["candidates"].as_array().unwrap().len(),1);
        assert_eq!(r["datum_candidates"]["datum_candidates"].as_array().unwrap().len(),4);
        assert!(inspect_full(&e,&t,Some(&c),Some("wrong")).is_err());
    }

}
