//! Goal-oriented orchestration of existing CLI jobs. No geometry, solver or AI implementation lives here.
use crate::{Job,Project,Report,run,stamp};
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Goal { Unified, Axial, Radial, Spatial, Parametric, Floating }
impl Goal {
    pub const ALL:[Self;6]=[Self::Unified,Self::Axial,Self::Radial,Self::Spatial,Self::Parametric,Self::Floating];
    pub fn label(self)->&'static str { match self {
        Self::Unified=>"Automatic model discovery",Self::Axial=>"Axial dimension chain",Self::Radial=>"Radial fit / clearance",
        Self::Spatial=>"Spatial assembly",Self::Parametric=>"Parametric / GD&T workflow",
        Self::Floating=>"Floating assembly",
    }}
    pub fn jobs(self,phase:Phase)->&'static [Job] {
        use Job::*;
        match (self,phase) {
            (Self::Unified,Phase::Discovery)=>&[Inspect,Contacts,Fits],
            (Self::Axial,Phase::Discovery)=>&[Inspect,Contacts],
            (Self::Radial,Phase::Discovery)=>&[Inspect,Fits],
            (Self::Spatial|Self::Floating,Phase::Discovery)=>&[Inspect,Contacts,Fits],
            (Self::Parametric,Phase::Discovery)=>&[Inspect],
            (Self::Unified,Phase::Draft)=>&[AutoModel],
            (Self::Unified,Phase::Analysis|Phase::Optimization)=>&[],
            (Self::Axial,Phase::Draft)=>&[DraftAxial],
            (Self::Radial,Phase::Draft)=>&[DraftRadial],
            (Self::Spatial,Phase::Draft)=>&[DraftSpatial],
            (Self::Parametric,Phase::Draft)=>&[ParametricAutoModel],
            (Self::Floating,Phase::Draft)=>&[], // no unreviewed floating solver input
            (Self::Axial,Phase::Analysis)=>&[ApprovedAxial],
            (Self::Radial,Phase::Analysis)=>&[ApprovedRadial],
            (Self::Spatial,Phase::Analysis)=>&[RigidQuality],
            (Self::Parametric,Phase::Analysis)=>&[ParametricWorkflow],
            (Self::Floating,Phase::Analysis)=>&[FloatingCaseQualification],
            (Self::Axial,Phase::Optimization)=>&[OptimizeShared],
            (Self::Radial,Phase::Optimization)=>&[OptimizeJointFit],
            (Self::Spatial,Phase::Optimization)=>&[OptimizeRigid],
            (Self::Parametric,Phase::Optimization)=>&[ParametricAllocationAdvice],
            (Self::Floating,Phase::Optimization)=>&[FloatingJointAllocation],
        }
    }
}
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Phase { Discovery, Draft, Analysis, Optimization }
impl Phase {
    pub const ANALYSIS:[Self;3]=[Self::Discovery,Self::Draft,Self::Analysis];
    pub fn label(self)->&'static str { match self{
        Self::Discovery=>"Geometry evidence",Self::Draft=>"Candidate model",
        Self::Analysis=>"Reviewed calculation",Self::Optimization=>"Allocation proposal",
    }}
    pub fn requires_confirmation(self)->bool { matches!(self,Self::Analysis|Self::Optimization) }
}
/// Attachment readiness only, not validity or engineering approval.
pub fn missing(project:&Project,goal:Goal,phase:Phase)->Vec<String> {
    let mut gaps=Vec::new();
    if project.document_key.is_none(){gaps.push("Load verified geometry".into());}
    if project.cli.as_os_str().is_empty(){gaps.push("Configure Tolerance CLI".into());}
    let jobs=goal.jobs(phase);
    if jobs.is_empty(){gaps.push("No route for this goal and phase; select a specific engineering target or reviewed scenario".into());}
    for &job in jobs {
        let args=project.jobs.get(&job);
        for (i,role) in job.roles().iter().enumerate(){
            if args.and_then(|a|a.get(i)).is_none_or(|p|p.as_os_str().is_empty()){
                gaps.push(format!("{}: {}",job.label(),role));
            }
        }
    }
    gaps
}
/// A bounded goal-specific route. Each invocation reuses the stamped CLI contract.
/// Acknowledgement is permission to calculate, never an engineering approval.
pub fn run_guided(project:&Project,goal:Goal,phase:Phase,acknowledged:bool)->Result<Vec<Report>,String>{
    let gaps=missing(project,goal,phase);
    if !gaps.is_empty(){return Err(gaps.join("; "))}
    if phase.requires_confirmation()&&!acknowledged{return Err("Confirm the attached reviewed request before calculation".into())}
    let jobs=goal.jobs(phase);
    let exe=stamp(&project.cli)?;
    let snapshots=jobs.iter().map(|&j|project.input_stamps(j)).collect::<Result<Vec<_>,_>>()?;
    let mut reports=Vec::with_capacity(jobs.len());
    for (&job,inputs) in jobs.iter().zip(&snapshots){
        if project.input_stamps(job)?!=*inputs||stamp(&project.cli)?!=exe{return Err("Workflow inputs changed before step".into())}
        let r=run(project,job)?;
        if r.inputs!=*inputs||r.executable!=exe{return Err("Workflow input snapshot mismatch".into())}
        reports.push(r);
    }
    for (&job,inputs) in jobs.iter().zip(&snapshots){
        if project.input_stamps(job)?!=*inputs||stamp(&project.cli)?!=exe{return Err("Workflow inputs changed; discard run".into())}
    }
    Ok(reports)
}
