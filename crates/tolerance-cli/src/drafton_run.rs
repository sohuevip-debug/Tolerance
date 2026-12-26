//! Invoke an explicitly supplied Drafton executable, not a new geometry parser.
use std::{fs,io::Write,path::Path,process::Command};
use serde_json::{json,Value};
use tolerance_assembly::contact::{self,ContactPolicy,TrimInput};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,Exchange};
pub fn inspect(exchange:&Path,trim:&Path,expected_revision:Option<&str>)->Result<Value,String>{
    let raw:Exchange=serde_json::from_slice(&fs::read(exchange).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    if expected_revision.is_some_and(|r|r!=raw.document_key){return Err("exported revision mismatch".into())}
    let scene=raw.validate().map_err(|e|format!("{e:?}"))?;
    if scene.faces.is_empty(){return Err("no verified analytic faces".into())}
    let t:TrimInput=serde_json::from_slice(&fs::read(trim).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    let report=contact::discover(&scene,&t,ContactPolicy::default())?;
    if report.truncated{return Err("contact search truncated; no complete report".into())}
    let planes=scene.faces.iter().filter(|f|matches!(&f.surface,AnalyticSurface::Plane(_))).count();
    let supported=t.planar_patches.len()-report.skipped_unsupported;
    Ok(json!({"document_key":scene.document_key,"producer":raw.producer,
        "occurrences_reported":raw.occurrences.len(),"verified_analytic_faces":scene.faces.len(),
        "verified_analytic_planes":planes,"usable_planar_trim_witnesses":supported,
        "analytic_planes_without_usable_trim":planes-supported,
        "diagnostics":scene.diagnostics,"contacts":report,
        "status":"verified_exchange_contract_and_planar_candidates_only",
        "cylindrical_native_trim":"not_exported","requires_engineering_confirmation":true}))
}
pub fn run(exe:&str,step:&str,dir:&str,revision:&str)->Result<(),String>{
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
    let status=Command::new(exe).arg("--tolerance-export").arg(step).arg(&exchange).arg(revision).arg(&trim)
        .status().map_err(|e|format!("Drafton could not start: {e}"))?;
    if !status.success(){return Err(format!("Drafton export failed: {status}; inspect {}",dir.display()))}
    let report=inspect(&exchange,&trim,Some(revision))?;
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
}
