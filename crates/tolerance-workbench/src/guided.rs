//! Goal-oriented orchestration of existing CLI jobs. No geometry, solver or AI implementation lives here.
use crate::{Job,Project,Report,run,stamp};
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Goal { Unified, Axial, SharedAxial, Radial, Joint, Spatial, Parametric, Floating }
impl Goal {
    pub const ALL:[Self;8]=[Self::Unified,Self::Axial,Self::SharedAxial,Self::Radial,Self::Joint,Self::Spatial,Self::Parametric,Self::Floating];
    pub fn label(self)->&'static str { match self {
        Self::Unified=>"Automatic model discovery",Self::Axial=>"Axial dimension chain",Self::SharedAxial=>"Shared axial targets",Self::Radial=>"Radial fit / clearance",Self::Joint=>"Joint axial / radial assembly",
        Self::Spatial=>"Spatial assembly",Self::Parametric=>"Parametric / GD&T workflow",
        Self::Floating=>"Floating assembly",
    }}
    pub fn jobs(self,phase:Phase)->&'static [Job] {
        use Job::*;
        match (self,phase) {
            (Self::Unified,Phase::Discovery)=>&[Inspect,Contacts,Fits],
            (Self::Axial|Self::SharedAxial,Phase::Discovery)=>&[Inspect,Contacts],
            (Self::Radial,Phase::Discovery)=>&[Inspect,Fits],
            (Self::Spatial|Self::Floating|Self::Joint,Phase::Discovery)=>&[Inspect,Contacts,Fits],
            (Self::Parametric,Phase::Discovery)=>&[Inspect],
            (Self::Unified,Phase::Draft)=>&[AutoModel],
            (Self::Unified,Phase::Analysis|Phase::Optimization)=>&[],
            (Self::Axial,Phase::Draft)=>&[DraftAxial],
            (Self::Radial,Phase::Draft)=>&[DraftRadial],
            (Self::Spatial|Self::Joint,Phase::Draft)=>&[DraftSpatial],
            (Self::Parametric,Phase::Draft)=>&[ParametricAutoModel],
            (Self::Floating|Self::SharedAxial,Phase::Draft)=>&[], // no unreviewed floating solver input
            (Self::Axial,Phase::Analysis)=>&[ApprovedAxial],
            (Self::SharedAxial,Phase::Analysis)=>&[Shared],
            (Self::Radial,Phase::Analysis)=>&[ApprovedRadial],
            (Self::Joint,Phase::Analysis)=>&[JointFit],
            (Self::Spatial,Phase::Analysis)=>&[RigidQuality],
            (Self::Parametric,Phase::Analysis)=>&[ParametricWorkflow],
            (Self::Floating,Phase::Analysis)=>&[FloatingCaseQualification],
            (Self::Axial|Self::SharedAxial,Phase::Optimization)=>&[OptimizeShared],
            (Self::Radial|Self::Joint,Phase::Optimization)=>&[OptimizeJointFit],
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

/// Status describes retained evidence, never a product pass or engineering sign-off.
#[derive(Clone,Debug,PartialEq,Eq)]
pub enum EvidenceState { Missing, Current, Stale, Unreadable }
#[derive(Clone,Debug)]
pub struct EvidenceRow {
    pub phase:Phase,pub job:Job,pub state:EvidenceState,
    pub reported_status:Option<String>,pub detail:Option<String>,
}
#[derive(Clone,Debug)]
pub struct Overview { pub goal:Goal,pub document_key:Option<String>,pub rows:Vec<EvidenceRow> }
/// Explicit refresh; hashing potentially large B-Rep inputs must not happen every UI frame.
/// History is bounded, therefore missing means no retained report, not never executed.
pub fn overview(project:&Project,goal:Goal)->Overview{
    let mut rows=Vec::new();
    for phase in [Phase::Discovery,Phase::Draft,Phase::Analysis,Phase::Optimization]{
        for &job in goal.jobs(phase){
            let retained=project.report.as_ref().filter(|r|r.job==job)
                .or_else(||project.report_history.iter().find(|r|r.job==job));
            let (state,reported_status,detail)=match retained{
                None=>(EvidenceState::Missing,None,None),
                Some(r)=>match project.report_is_current(r){
                    Ok(true)=>(EvidenceState::Current,r.payload.get("status").and_then(|s|s.as_str()).map(str::to_owned),None),
                    Ok(false)=>(EvidenceState::Stale,None,Some("Geometry, scenario or executable stamp changed".into())),
                    Err(e)=>(EvidenceState::Unreadable,None,Some(e)),
                }
            };
            rows.push(EvidenceRow{phase,job,state,reported_status,detail});
        }
    }
    Overview{goal,document_key:project.document_key.clone(),rows}
}

/// Only known source/template pairs are routable. Arbitrary report JSON must
/// not be guessed into a solver request by filename or semantic similarity.
pub fn template_destination(source:Job,template:&str)->Option<(Job,usize)>{
    use Job::*;
    match (source,template){
        (FloatingJointAllocation,"joint-allocation-review.json")=>Some((FloatingJointAllocationReview,0)),
        (FloatingJointAllocationReview,"joint-allocation-rebuild.json")=>Some((FloatingJointAllocationRebuild,0)),
        (FloatingObservedCover,"observed-route-options.json")=>Some((FloatingObservedRouteOptions,0)),
        (ParametricReviewPacket,"semantic-review-round.json")=>Some((ParametricReviewRound,0)),
        (ParametricExtremes,"controlling-case-replay.json")=>Some((ParametricReplay,0)),
        _=>None,
    }
}
