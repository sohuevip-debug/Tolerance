//! Desktop project service. Calls the existing Rust CLI without a shell.
//! Reports are pinned to every input byte stream and the CLI executable.
use serde::{Deserialize,Serialize};
use serde_json::Value;
use sha2::{Digest,Sha256};
use std::{collections::BTreeMap,fs,io::{Read,Write},path::{Path,PathBuf},process::{Command,Stdio},sync::atomic::{AtomicU64,Ordering}};
use tolerance_assembly::{contact::{self,TrimInput,ContactPolicy},fit::{self,CylinderTrimInput,FitPolicy}};
use tolerance_drafton_bridge::exchange::{Exchange,ValidatedScene};
const MAX_JSON:u64=128*1024*1024;
const MAX_REPORT:u64=16*1024*1024;
static NEXT:AtomicU64=AtomicU64::new(0);
fn nonce()->String{format!("{}-{}",std::process::id(),NEXT.fetch_add(1,Ordering::Relaxed))}
#[derive(Clone,Debug,Default,Serialize,Deserialize,PartialEq,Eq)]
#[serde(deny_unknown_fields)]
pub struct GeometryFiles{pub exchange:PathBuf,pub planes:PathBuf,pub cylinders:PathBuf,#[serde(default)] pub display:Option<PathBuf>}
impl GeometryFiles{pub fn paths(&self)->[&Path;3]{[&self.exchange,&self.planes,&self.cylinders]}}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq,Eq)]
#[serde(deny_unknown_fields)]
pub struct Stamp{pub path:PathBuf,pub sha256:String,pub bytes:u64}
pub fn stamp(path:&Path)->Result<Stamp,String>{
    let path=fs::canonicalize(path).map_err(|e|format!("{}: {e}",path.display()))?;
    let mut file=fs::File::open(&path).map_err(|e|e.to_string())?;
    let m=file.metadata().map_err(|e|e.to_string())?;
    if !m.is_file()||m.len()>2*1024*1024*1024{return Err("input is not a regular file or exceeds 2 GiB".into())}
    let mut hash=Sha256::new();let mut buf=[0;65536];let mut bytes=0u64;
    loop{let n=file.read(&mut buf).map_err(|e|e.to_string())?;if n==0{break}bytes+=n as u64;
        if bytes>2*1024*1024*1024{return Err("input exceeded file budget while reading".into())}hash.update(&buf[..n]);}
    if bytes!=m.len(){return Err("input changed while hashing".into())}
    Ok(Stamp{path,sha256:format!("{:x}",hash.finalize()),bytes})
}
fn read_json<T:serde::de::DeserializeOwned>(p:&Path,max:u64)->Result<T,String>{
    let f=fs::File::open(p).map_err(|e|format!("{}: {e}",p.display()))?;
    let mut bytes=Vec::new();f.take(max+1).read_to_end(&mut bytes).map_err(|e|e.to_string())?;
    if bytes.len() as u64>max{return Err(format!("JSON exceeds file budget: {}",p.display()))}
    serde_json::from_slice(&bytes).map_err(|e|format!("{}: {e}",p.display()))
}
pub struct Geometry{
    pub scene:ValidatedScene,pub planes:TrimInput,pub cylinders:CylinderTrimInput,
    pub parametric_patches:Vec<tolerance_drafton_bridge::parametric::WorldPatch>,
    pub stamps:Vec<Stamp>,pub coverage_warning:bool,
    pub display:Option<tolerance_drafton_bridge::display::DisplayMesh>,pub display_stamp:Option<Stamp>,
}
pub fn load_geometry(files:&GeometryFiles)->Result<Geometry,String>{
    let before=files.paths().into_iter().map(stamp).collect::<Result<Vec<_>,_>>()?;
    let raw:Exchange=read_json(&files.exchange,MAX_JSON)?;
    let scene=raw.validate().map_err(|e|format!("{e:?}"))?;
    let parametric_patches=tolerance_drafton_bridge::parametric::catalog(&raw).map_err(|e|format!("{e:?}"))?;
    if scene.faces.is_empty()&&parametric_patches.is_empty(){return Err("no verified analytic or reviewed parametric B-Rep faces".into())}
    let planes:TrimInput=read_json(&files.planes,MAX_JSON)?;
    let cylinders:CylinderTrimInput=read_json(&files.cylinders,MAX_JSON)?;
    let p=contact::discover(&scene,&planes,ContactPolicy::default())?;
    let c=fit::discover(&scene,&cylinders,FitPolicy::default())?;
    let after=files.paths().into_iter().map(stamp).collect::<Result<Vec<_>,_>>()?;
    if before!=after{return Err("geometry inputs changed while loading".into())}
    let warning=p.truncated||c.truncated||p.skipped_unsupported>0||c.skipped_unsupported>0||
        !scene.diagnostics.is_empty()||planes.planar_patches.len()+cylinders.cylinders.len()!=scene.faces.len();
    let (display,display_stamp)=if let Some(path)=&files.display{
        let d_before=stamp(path)?;let d:tolerance_drafton_bridge::display::DisplayMesh=read_json(path,MAX_JSON)?;
        d.validate(&scene)?;let d_after=stamp(path)?;
        if d_before!=d_after{return Err("display input changed while loading".into())}
        (Some(d),Some(d_after))
    }else{(None,None)};
    Ok(Geometry{scene,planes,cylinders,parametric_patches,stamps:after,coverage_warning:warning,display,display_stamp})
}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq,Eq,PartialOrd,Ord)]
#[serde(rename_all="snake_case")]
pub enum Job{AutoModel,ConstraintAudit,FloatingEnvelope,Gdt,PatternPosition,RigidContact,RigidQuality,OptimizeRigid,Inspect,Contacts,Fits,Discover,DraftAxial,ApprovedAxial,DraftRadial,ApprovedRadial,DraftSpatial,Shared,OptimizeShared,JointFit,OptimizeJointFit,ParametricContact,ParametricFeatures,ParametricRank,ParametricFeedback,ParametricAutoModel,ParametricReview,ParametricConstraints,ParametricPose,ParametricPropagation,ParametricSensitivity,ParametricQuality,ParametricRisk,ParametricAllocation,ParametricRouteAllocation,ParametricContinuousAllocation,ParametricAllocationAdvice,ParametricProfile,GroupProfile,ParametricKnowledge,ParametricDatumTargets,ParametricContribution,ParametricTargets,ParametricScenarioEdit,ParametricChainGraph,ParametricAllocationCompare,ParametricPoseDiagnostic,ParametricJointSensitivity,ParametricAllocationReview,ParametricExtremes,ParametricTradeoffs,ParametricProcessUncertainty,ParametricReviewPacket,ParametricReviewRound,ParametricWorkflow,ParametricReplay,ParametricJointGdt,ParametricJointGdtPolicy,ParametricJointPattern,ParametricGdtSpecOptions,ParametricGdtProcessPlan,ParametricGdtProcessOptions,ParametricGdtObservationIntake,FloatingCaseQualification,FloatingCaseProcessOptions,FloatingCaseSensitivity,FloatingDatumDiagnostics,FloatingCaseInteractions,FloatingCaseCoalitions,FloatingTargetConflicts,FloatingManufacturingProjection,FloatingJointProjection,FloatingJointAllocation,FloatingJointAllocationReview,FloatingAdaptiveProjection,FloatingBoxExpansion,FloatingJointAllocationRebuild,FloatingHighdimensional,FloatingObservedCover,FloatingObservedRouteOptions}
impl Job{
    pub const ALL:[Self;80]=[Self::AutoModel,Self::ConstraintAudit,Self::FloatingEnvelope,Self::Gdt,Self::PatternPosition,Self::RigidContact,Self::RigidQuality,Self::OptimizeRigid,Self::Inspect,Self::Contacts,Self::Fits,Self::Discover,Self::DraftAxial,Self::ApprovedAxial,Self::DraftRadial,Self::ApprovedRadial,Self::DraftSpatial,Self::Shared,Self::OptimizeShared,Self::JointFit,Self::OptimizeJointFit,Self::ParametricContact,Self::ParametricFeatures,Self::ParametricRank,Self::ParametricFeedback,Self::ParametricAutoModel,Self::ParametricReview,Self::ParametricConstraints,Self::ParametricPose,Self::ParametricPropagation,Self::ParametricSensitivity,Self::ParametricQuality,Self::ParametricRisk,Self::ParametricAllocation,Self::ParametricRouteAllocation,Self::ParametricContinuousAllocation,Self::ParametricAllocationAdvice,Self::ParametricProfile,Self::GroupProfile,Self::ParametricKnowledge,Self::ParametricDatumTargets,Self::ParametricContribution,Self::ParametricTargets,Self::ParametricScenarioEdit,Self::ParametricChainGraph,Self::ParametricAllocationCompare,Self::ParametricPoseDiagnostic,Self::ParametricJointSensitivity,Self::ParametricAllocationReview,Self::ParametricExtremes,Self::ParametricTradeoffs,Self::ParametricProcessUncertainty,Self::ParametricReviewPacket,Self::ParametricReviewRound,Self::ParametricWorkflow,Self::ParametricReplay,Self::ParametricJointGdt,Self::ParametricJointGdtPolicy,Self::ParametricJointPattern,Self::ParametricGdtSpecOptions,Self::ParametricGdtProcessPlan,Self::ParametricGdtProcessOptions,Self::ParametricGdtObservationIntake,Self::FloatingCaseQualification,Self::FloatingCaseProcessOptions,Self::FloatingCaseSensitivity,Self::FloatingDatumDiagnostics,Self::FloatingCaseInteractions,Self::FloatingCaseCoalitions,Self::FloatingTargetConflicts,Self::FloatingManufacturingProjection,Self::FloatingJointProjection,Self::FloatingJointAllocation,Self::FloatingJointAllocationReview,Self::FloatingAdaptiveProjection,Self::FloatingBoxExpansion,Self::FloatingJointAllocationRebuild,Self::FloatingHighdimensional,Self::FloatingObservedCover,Self::FloatingObservedRouteOptions];
    pub fn label(self)->&'static str{match self{
        Self::ParametricKnowledge=>"Parametric standard / process knowledge",
        Self::ParametricDatumTargets=>"Parametric 3-2-1 datum-target drafts",
        Self::ParametricContribution=>"Parametric signed contribution / face indicators",
        Self::ParametricTargets=>"Native functional target dimensions",
        Self::ParametricScenarioEdit=>"Reviewed numerical scenario revision",
        Self::ParametricChainGraph=>"Reviewed multi-loop and target dependency graph",
        Self::ParametricAllocationCompare=>"Paired allocation comparison",
        Self::ParametricPoseDiagnostic=>"Local constraint rank diagnosis",
        Self::ParametricJointSensitivity=>"Multi-target sensitivity matrix",
        Self::ParametricAllocationReview=>"Engineering allocation review",
        Self::ParametricExtremes=>"Nonlinear observed extreme search",
        Self::ParametricTradeoffs=>"Multi-policy cost and quality tradeoffs",
        Self::ParametricProcessUncertainty=>"Process model uncertainty",
        Self::ParametricReviewPacket=>"AI semantic review packet",
        Self::ParametricReviewRound=>"AI semantic correction archive",
        Self::ParametricWorkflow=>"Reviewed no-PMI workflow",
        Self::ParametricReplay=>"Controlling manufacturing case replay",
        Self::ParametricJointGdt=>"Case-linked GD&T analysis",
        Self::ParametricJointGdtPolicy=>"Common datum group qualification",
        Self::ParametricJointPattern=>"Same-case composite axis pattern",
        Self::ParametricGdtSpecOptions=>"Observed-case GD&T specification options",
        Self::ParametricGdtProcessPlan=>"GD&T process observation plan",
        Self::ParametricGdtProcessOptions=>"Fixed-specification GD&T process options",
        Self::ParametricGdtObservationIntake=>"GD&T route observation intake",
        Self::FloatingCaseQualification=>"Fixed-state floating qualification",
        Self::FloatingCaseProcessOptions=>"Fixed-state floating process options",
        Self::FloatingCaseSensitivity=>"Fixed-state floating challenge sensitivity",
        Self::FloatingCaseInteractions=>"Fixed-state two-variable interaction",
        Self::FloatingCaseCoalitions=>"Multi-variable coalition qualification",
        Self::FloatingTargetConflicts=>"Selected target conflict localization",
        Self::FloatingManufacturingProjection=>"Conditional manufacturing-domain projection",
        Self::FloatingJointProjection=>"Joint manufacturing-domain projection",
        Self::FloatingJointAllocation=>"Conditional joint tolerance allocation",
        Self::FloatingJointAllocationReview=>"Joint allocation engineering review",
        Self::FloatingAdaptiveProjection=>"Adaptive joint manufacturing projection",
        Self::FloatingBoxExpansion=>"Reviewed tolerance-box expansion",
        Self::FloatingJointAllocationRebuild=>"Independent reviewed allocation rebuild",
        Self::FloatingHighdimensional=>"High-dimensional joint tolerance screening",
        Self::FloatingObservedCover=>"External joint-record cover assessment",
        Self::FloatingObservedRouteOptions=>"External joint-record route cost tradeoffs",
        Self::FloatingDatumDiagnostics=>"Counterfactual datum stage diagnostics",
        Self::ParametricContact=>"B-Rep parametric contact candidates",
        Self::ParametricFeatures=>"B-Rep AI semantic feature extraction",
        Self::ParametricRank=>"B-Rep AI semantic ranking",
        Self::ParametricFeedback=>"Reviewed AI semantic feedback",
        Self::ParametricAutoModel=>"No-PMI parametric model draft",
        Self::ParametricReview=>"Reviewed parametric model handoff",
        Self::ParametricConstraints=>"Parametric contact constraints",
        Self::ParametricPose=>"Parametric finite assembly pose",
        Self::ParametricPropagation=>"Parametric manufacturing propagation",
        Self::ParametricSensitivity=>"Parametric sensitivity and interactions",
        Self::ParametricQuality=>"Parametric joint process quality",
        Self::ParametricRisk=>"Parametric assembly risk and capability",
        Self::ParametricAllocation=>"Parametric discrete process allocation",
        Self::ParametricRouteAllocation=>"Parametric multi-route optimization",
        Self::ParametricContinuousAllocation=>"Parametric continuous process optimization",
        Self::ParametricAllocationAdvice=>"Parametric allocation recommendations",
        Self::ParametricProfile=>"Reviewed parametric profile",
        Self::GroupProfile=>"Reviewed grouped surface profile",
        Self::AutoModel=>"AI unified model generation",Self::ConstraintAudit=>"Constraint audit / free DOF",Self::FloatingEnvelope=>"Bounded floating assembly envelope",Self::Gdt=>"Confirmed GD&T checks",Self::PatternPosition=>"Reviewed hole pattern position",Self::RigidContact=>"Nonlinear rigid assembly contact",Self::RigidQuality=>"Nonlinear process quality",Self::OptimizeRigid=>"Optimize nonlinear process options",Self::Inspect=>"Inspect B-Rep",Self::Contacts=>"Planar contacts",Self::Fits=>"Hole / shaft fits",
        Self::Discover=>"Discover functional gaps",Self::DraftAxial=>"AI axial model draft",Self::ApprovedAxial=>"Approved axial analysis",
        Self::DraftRadial=>"AI radial model draft",Self::ApprovedRadial=>"Approved radial analysis",Self::DraftSpatial=>"Spatial model draft",
        Self::Shared=>"Shared stack-ups",Self::OptimizeShared=>"Optimize shared stack-ups",Self::JointFit=>"Joint fit & quality",Self::OptimizeJointFit=>"Optimize joint fit",
    }}
    pub fn roles(self)->&'static [&'static str]{match self{
        Self::ParametricKnowledge=>&["Reviewed knowledge request"],
        Self::ParametricDatumTargets=>&["Datum-target request","Trained semantic model"],
        Self::ParametricContribution=>&["Reviewed contribution scenario"],
        Self::ParametricTargets=>&["Native functional target request"],
        Self::ParametricScenarioEdit=>&["Reviewed scenario edit request"],
        Self::ParametricChainGraph=>&["Reviewed propagation scenario"],
        Self::ParametricAllocationCompare=>&["Paired allocation request"],
        Self::ParametricPoseDiagnostic=>&["Reviewed pose diagnostic request"],
        Self::ParametricJointSensitivity=>&["Reviewed joint sensitivity request"],
        Self::ParametricAllocationReview=>&["Engineering allocation review request"],
        Self::ParametricExtremes=>&["Reviewed extreme search request"],
        Self::ParametricTradeoffs=>&["Reviewed allocation tradeoff request"],
        Self::ParametricProcessUncertainty=>&["Reviewed process uncertainty request"],
        Self::ParametricReviewPacket=>&["Draft review packet request","Trained semantic model"],
        Self::ParametricReviewRound=>&["Completed review round request","Trained semantic model"],
        Self::ParametricWorkflow=>&["Reviewed workflow request","Trained semantic model"],
        Self::ParametricReplay=>&["Reviewed replay request"],
        Self::ParametricJointGdt=>&["Reviewed joint GD&T request"],
        Self::ParametricJointGdtPolicy=>&["Reviewed common datum policy request"],
        Self::ParametricJointPattern=>&["Reviewed joint pattern request"],
        Self::ParametricGdtSpecOptions=>&["Reviewed specification option request"],
        Self::ParametricGdtProcessPlan=>&["Reviewed process observation planning request"],
        Self::ParametricGdtProcessOptions=>&["Reviewed route evaluation request with observations"],
        Self::ParametricGdtObservationIntake=>&["Completed route observation intake request"],
        Self::FloatingCaseQualification=>&["Reviewed floating fixed-case request"],
        Self::FloatingCaseProcessOptions=>&["Reviewed floating route case request"],
        Self::FloatingCaseSensitivity=>&["Reviewed floating challenge request"],
        Self::FloatingCaseInteractions=>&["Reviewed two-variable interaction request"],
        Self::FloatingCaseCoalitions=>&["Reviewed multi-variable coalition request"],
        Self::FloatingTargetConflicts=>&["Reviewed target conflict request"],
        Self::FloatingManufacturingProjection=>&["Reviewed manufacturing projection request"],
        Self::FloatingJointProjection=>&["Reviewed joint manufacturing projection request"],
        Self::FloatingJointAllocation=>&["Reviewed joint allocation request"],
        Self::FloatingJointAllocationReview=>&["Explicit joint allocation engineering review request"],
        Self::FloatingAdaptiveProjection=>&["Reviewed adaptive projection request"],
        Self::FloatingBoxExpansion=>&["Reviewed tolerance expansion request"],
        Self::FloatingJointAllocationRebuild=>&["Independent reanalysis request"],
        Self::FloatingHighdimensional=>&["Reviewed high-dimensional candidate request"],
        Self::FloatingObservedCover=>&["Reviewed external joint records and adaptive cover request"],
        Self::FloatingObservedRouteOptions=>&["Reviewed observed route cost comparison request"],
        Self::FloatingDatumDiagnostics=>&["Reviewed counterfactual datum diagnostic request"],
        Self::ParametricContact=>&["Contact search request"],
        Self::ParametricFeatures=>&["Semantic feature request"],
        Self::ParametricRank=>&["Semantic feature request","Trained semantic model"],
        Self::ParametricFeedback=>&["Semantic feature request","Engineering feedback"],
        Self::ParametricAutoModel=>&["Parametric model request","Trained semantic model"],
        Self::ParametricReview=>&["Parametric model request","Trained semantic model","Engineering review"],
        Self::ParametricConstraints=>&["Reviewed constraint scenario"],
        Self::ParametricPose=>&["Reviewed finite pose scenario"],
        Self::ParametricPropagation=>&["Reviewed propagation scenario"],
        Self::ParametricSensitivity=>&["Reviewed sensitivity scenario"],
        Self::ParametricQuality=>&["Reviewed joint process scenario"],
        Self::ParametricRisk=>&["Reviewed risk scenario"],
        Self::ParametricAllocation=>&["Reviewed allocation scenario"],
        Self::ParametricRouteAllocation=>&["Reviewed route allocation scenario"],
        Self::ParametricContinuousAllocation=>&["Reviewed continuous allocation scenario"],
        Self::ParametricAllocationAdvice=>&["Reviewed allocation scenario"],
        Self::ParametricProfile=>&["Reviewed profile scenario"],
        Self::GroupProfile=>&["Reviewed group profile scenario"],
        Self::ConstraintAudit=>&["Confirmed mobility scenario"],Self::FloatingEnvelope=>&["Reviewed floating assembly scenario"],Self::Gdt=>&["Confirmed GD&T scenario"],Self::PatternPosition=>&["Reviewed pattern scenario"],Self::RigidContact=>&["Reviewed rigid contact scenario"],Self::RigidQuality=>&["Reviewed nonlinear process scenario"],Self::OptimizeRigid=>&["Reviewed process option scenario"],
        Self::AutoModel=>&["Automatic model request","Semantic model","Axial catalog","Diameter catalogs","Process context"],
        Self::Inspect|Self::Contacts|Self::Fits=>&[],
        Self::Discover=>&["Semantic model","Target policy"],
        Self::DraftAxial|Self::DraftRadial=>&["Request","Semantic model","Catalog","Process context"],
        Self::ApprovedAxial=>&["Target","Catalog","Process context","Approval"],
        Self::ApprovedRadial=>&["Diameter catalogs","Process context","Approval"],
        Self::DraftSpatial=>&["Spatial request"],
        Self::Shared=>&["Catalog","Process context","Shared scenario"],
        Self::OptimizeShared=>&["Catalog","Process context","Shared scenario","Allocation policy"],
        Self::JointFit=>&["Joint scenario"],Self::OptimizeJointFit=>&["Joint scenario","Allocation policy"],
    }}
    pub fn is_parametric(self)->bool{matches!(self,Self::ParametricContact|Self::ParametricFeatures|Self::ParametricRank|Self::ParametricFeedback|Self::ParametricAutoModel|Self::ParametricReview|Self::ParametricConstraints|Self::ParametricPose|Self::ParametricPropagation|Self::ParametricSensitivity|Self::ParametricQuality|Self::ParametricRisk|Self::ParametricAllocation|Self::ParametricRouteAllocation|Self::ParametricContinuousAllocation|Self::ParametricAllocationAdvice|Self::ParametricProfile|Self::GroupProfile|Self::ParametricKnowledge|Self::ParametricDatumTargets|Self::ParametricContribution|Self::ParametricTargets|Self::ParametricScenarioEdit|Self::ParametricChainGraph|Self::ParametricAllocationCompare|Self::ParametricPoseDiagnostic|Self::ParametricJointSensitivity|Self::ParametricAllocationReview|Self::ParametricExtremes|Self::ParametricTradeoffs|Self::ParametricProcessUncertainty|Self::ParametricReviewPacket|Self::ParametricReviewRound|Self::ParametricWorkflow|Self::ParametricReplay|Self::ParametricJointGdt|Self::ParametricJointGdtPolicy|Self::ParametricJointPattern|Self::ParametricGdtSpecOptions|Self::ParametricGdtProcessPlan|Self::ParametricGdtProcessOptions|Self::ParametricGdtObservationIntake)}
    fn args(self,g:&GeometryFiles,extra:&[PathBuf])->Result<Vec<std::ffi::OsString>,String>{
        use std::ffi::OsString;
        if extra.len()!=self.roles().len()||extra.iter().any(|p|p.as_os_str().is_empty()){return Err("missing required job files".into())}
        if self==Self::Inspect{return Ok([OsString::from("--inspect-export"),g.exchange.as_os_str().into(),g.planes.as_os_str().into(),g.cylinders.as_os_str().into()].into())}
        if self==Self::RigidContact{return Ok([OsString::from("--brep"),g.exchange.as_os_str().into(),OsString::from("--rigid-contact"),extra[0].as_os_str().into(),g.planes.as_os_str().into(),g.cylinders.as_os_str().into()].into())}
        let (flag,planar,cyl)=match self{
        Self::ParametricKnowledge=>("--parametric-knowledge",false,false),
        Self::ParametricDatumTargets=>("--parametric-datum-targets",false,false),
        Self::ParametricContribution=>("--parametric-contribution",false,false),
        Self::ParametricTargets=>("--parametric-targets",false,false),
        Self::ParametricScenarioEdit=>("--parametric-edit-scenario",false,false),
        Self::ParametricChainGraph=>("--parametric-chain-graph",false,false),
        Self::ParametricAllocationCompare=>("--parametric-allocation-compare",false,false),
        Self::ParametricPoseDiagnostic=>("--parametric-pose-diagnostic",false,false),
        Self::ParametricJointSensitivity=>("--parametric-joint-sensitivity",false,false),
        Self::ParametricAllocationReview=>("--parametric-allocation-review",false,false),
        Self::ParametricExtremes=>("--parametric-extremes",false,false),
        Self::ParametricTradeoffs=>("--parametric-tradeoffs",false,false),
        Self::ParametricProcessUncertainty=>("--parametric-process-uncertainty",false,false),
        Self::ParametricReviewPacket=>("--parametric-review-packet",false,false),
        Self::ParametricReviewRound=>("--parametric-review-round",false,false),
        Self::ParametricWorkflow=>("--parametric-workflow",false,false),
        Self::ParametricReplay=>("--parametric-replay",false,false),
        Self::ParametricJointGdt=>("--parametric-joint-gdt",false,false),
        Self::ParametricJointGdtPolicy=>("--parametric-joint-gdt-policy",false,false),
        Self::ParametricJointPattern=>("--parametric-joint-pattern",false,true),
        Self::ParametricGdtSpecOptions=>("--parametric-gdt-spec-options",false,false),
        Self::ParametricGdtProcessPlan=>("--parametric-gdt-process-plan",false,false),
        Self::ParametricGdtProcessOptions=>("--parametric-gdt-process-options",false,true),
        Self::ParametricGdtObservationIntake=>("--parametric-gdt-observation-intake",false,false),
        Self::FloatingCaseQualification=>("--floating-case-qualification",true,true),
        Self::FloatingCaseProcessOptions=>("--floating-case-process-options",true,true),
        Self::FloatingCaseSensitivity=>("--floating-case-sensitivity",true,true),
        Self::FloatingCaseInteractions=>("--floating-case-interactions",true,true),
        Self::FloatingCaseCoalitions=>("--floating-case-coalitions",true,true),
        Self::FloatingTargetConflicts=>("--floating-target-conflicts",true,true),
        Self::FloatingManufacturingProjection=>("--floating-manufacturing-projection",true,true),
        Self::FloatingJointProjection=>("--floating-joint-projection",true,true),
        Self::FloatingJointAllocation=>("--floating-joint-allocation",true,true),
        Self::FloatingJointAllocationReview=>("--floating-joint-allocation-review",true,true),
        Self::FloatingAdaptiveProjection=>("--floating-adaptive-projection",true,true),
        Self::FloatingBoxExpansion=>("--floating-box-expansion",true,true),
        Self::FloatingJointAllocationRebuild=>("--floating-joint-allocation-rebuild",true,true),
        Self::FloatingHighdimensional=>("--floating-highdimensional",true,true),
        Self::FloatingObservedCover=>("--floating-observed-cover",true,true),
        Self::FloatingObservedRouteOptions=>("--floating-observed-route-options",true,true),
        Self::FloatingDatumDiagnostics=>("--floating-datum-diagnostics",true,true),
        Self::ParametricContact=>("--parametric-contact",false,false),
        Self::ParametricFeatures=>("--parametric-semantic-features",false,false),
        Self::ParametricRank=>("--parametric-semantic-rank",false,false),
        Self::ParametricFeedback=>("--parametric-semantic-feedback",false,false),
        Self::ParametricAutoModel=>("--parametric-auto-model",false,false),
        Self::ParametricReview=>("--parametric-review-model",false,false),
        Self::ParametricConstraints=>("--parametric-constraints",false,false),
        Self::ParametricPose=>("--parametric-pose",false,false),
        Self::ParametricPropagation=>("--parametric-propagation",false,false),
        Self::ParametricSensitivity=>("--parametric-sensitivity",false,false),
        Self::ParametricQuality=>("--parametric-quality",false,false),
        Self::ParametricRisk=>("--parametric-risk",false,false),
        Self::ParametricAllocation=>("--parametric-allocate",false,false),
        Self::ParametricRouteAllocation=>("--parametric-route-allocation",false,false),
        Self::ParametricContinuousAllocation=>("--parametric-continuous-allocation",false,false),
        Self::ParametricAllocationAdvice=>("--parametric-allocation-advice",false,false),
        Self::ParametricProfile=>("--parametric-profile",false,false),
        Self::GroupProfile=>("--group-profile",false,false),
            Self::AutoModel=>("--auto-model",true,true),Self::RigidQuality=>("--rigid-quality",true,true),Self::OptimizeRigid=>("--optimize-rigid",true,true),Self::ConstraintAudit=>("--constraint-audit",true,true),Self::FloatingEnvelope=>("--floating-envelope",true,true),Self::Gdt=>("--gdt",false,false),Self::PatternPosition=>("--pattern-position",false,true),Self::Inspect|Self::RigidContact=>unreachable!(),Self::Contacts=>("--contacts",true,false),Self::Fits=>("--fits",false,true),
            Self::Discover=>("--discover-targets",true,true),Self::DraftAxial=>("--draft-model",true,true),
            Self::ApprovedAxial=>("--approved-stackup",true,false),Self::DraftRadial=>("--draft-radial",true,true),
            Self::ApprovedRadial=>("--approved-radial",false,true),Self::DraftSpatial=>("--draft-spatial",true,true),
            Self::Shared=>("--shared-stackup",true,false),Self::OptimizeShared=>("--optimize-shared",true,false),
            Self::JointFit=>("--joint-fit",true,true),Self::OptimizeJointFit=>("--optimize-joint-fit",true,true),
        };
        let mut args=vec![OsString::from("--brep"),g.exchange.as_os_str().into(),flag.into()];
        if planar{args.push(g.planes.as_os_str().into())}if cyl{args.push(g.cylinders.as_os_str().into())}
        args.extend(extra.iter().map(|x|x.as_os_str().to_owned()));Ok(args)
    }
}
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Report{pub job:Job,pub document_key:String,pub inputs:Vec<Stamp>,pub executable:Stamp,pub payload:Value}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq,Eq)]
#[serde(deny_unknown_fields)]
pub struct NativeOrigin{
    pub document_key:String,pub source_step:Stamp,pub drafton_executable:Stamp,pub import_cli:Stamp,pub exchange_inputs:Vec<Stamp>,
}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq,Eq)]
#[serde(rename_all="snake_case")]
pub enum NativeScope{Nominal,VerifiedRigid,RepresentativeRigidOnly}
impl NativeScope{pub const ALL:[Self;3]=[Self::Nominal,Self::VerifiedRigid,Self::RepresentativeRigidOnly];
    pub fn label(self)->&'static str{match self{Self::Nominal=>"Nominal solids",Self::VerifiedRigid=>"Verified assembly pose",Self::RepresentativeRigidOnly=>"Representative process pose (rigid only)"}}
}
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NativeCheck{
    pub origin:NativeOrigin,pub scope:NativeScope,pub analysis_sha256:Option<String>,
    pub request:Value,pub native_report:Value,pub summary:tolerance_drafton_bridge::interference::Summary,
}
#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Project{
    pub schema_version:u32,pub title:String,pub geometry:GeometryFiles,pub document_key:Option<String>,
    pub geometry_stamps:Vec<Stamp>,pub cli:PathBuf,pub drafton:PathBuf,
    pub jobs:BTreeMap<Job,Vec<PathBuf>>,pub report:Option<Report>,
    /// Most recent different-job reports for this geometry revision.
    #[serde(default)]pub report_history:Vec<Report>,
    #[serde(default)]pub casebook:casebook::CaseBook,
    #[serde(default)]pub native_origin:Option<NativeOrigin>,#[serde(default)]pub native_check:Option<NativeCheck>,
}
impl Default for Project{fn default()->Self{Self{schema_version:1,title:"Untitled analysis".into(),geometry:GeometryFiles::default(),document_key:None,
    geometry_stamps:vec![],cli:PathBuf::new(),drafton:PathBuf::new(),jobs:BTreeMap::new(),report:None,report_history:Vec::new(),casebook:casebook::CaseBook::default(),native_origin:None,native_check:None}}}
impl Project{
    pub fn open(path:&Path)->Result<Self,String>{
        let p:Self=read_json(path,MAX_JSON)?;
        if p.schema_version!=1||p.title.trim().is_empty(){return Err("unsupported project schema or empty title".into())}
        if p.jobs.iter().any(|(j,a)|a.len()!=j.roles().len())||p.report_history.len()>4{
            return Err("project job input or history schema mismatch".into())
        }
        let mut history_jobs=std::collections::BTreeSet::new();
        if p.report_history.iter().any(|r|p.document_key.as_ref()!=Some(&r.document_key)||!history_jobs.insert(r.job)||
            p.report.as_ref().is_some_and(|active|active.job==r.job)){return Err("project history revision or job mismatch".into())}
        p.casebook.validate()?;
        Ok(p)
    }
    pub fn save(&self,path:&Path)->Result<(),String>{write_json(path,self)}
    pub fn bind(&mut self,g:&Geometry){
        if self.document_key.as_ref()!=Some(&g.scene.document_key)||self.geometry_stamps!=g.stamps{self.report=None;self.report_history.clear();self.casebook.active=None;self.native_origin=None;self.native_check=None}
        self.document_key=Some(g.scene.document_key.clone());self.geometry_stamps=g.stamps.clone();
    }
    pub fn args_mut(&mut self,j:Job)->&mut Vec<PathBuf>{self.jobs.entry(j).or_insert_with(||vec![PathBuf::new();j.roles().len()])}
    fn archive_active(&mut self){
        if let Some(r)=self.report.take(){
            if self.document_key.as_ref()==Some(&r.document_key){
                self.report_history.retain(|old|old.job!=r.job);
                self.report_history.push(r);
                if self.report_history.len()>4{self.report_history.remove(0);}
            }
        }
    }
    pub fn record_report(&mut self,r:Report){
        self.archive_active();self.report_history.retain(|old|old.job!=r.job);
        self.report=Some(r);
    }
    pub fn invalidate(&mut self){self.archive_active();self.native_check=None;}
    pub fn restore_report(&mut self,index:usize)->Result<(),String>{
        let r=self.report_history.get(index).ok_or("missing historical analysis")?;
        if !self.report_is_current(r)?{return Err("historical report inputs changed; rerun analysis".into())}
        let r=self.report_history.remove(index);
        self.record_report(r);
        if self.native_check.as_ref().is_some_and(|c|c.scope!=NativeScope::Nominal){self.native_check=None;}
        Ok(())
    }
    pub fn report_is_current(&self,r:&Report)->Result<bool,String>{
        if self.document_key.as_ref()!=Some(&r.document_key){return Ok(false)}
        let inputs=self.input_stamps(r.job)?;
        Ok(inputs.get(..3)==Some(self.geometry_stamps.as_slice())&&inputs==r.inputs&&stamp(&self.cli)?==r.executable)
    }
    pub fn report_current(&self)->Result<bool,String>{
        let Some(r)=&self.report else{return Ok(false)};
        self.report_is_current(r)
    }
    fn input_stamps(&self,j:Job)->Result<Vec<Stamp>,String>{
        let extra=self.jobs.get(&j).map(Vec::as_slice).unwrap_or(&[]);
        if extra.len()!=j.roles().len(){return Err("missing job files".into())}
        self.geometry.paths().into_iter().chain(extra.iter().map(PathBuf::as_path)).map(stamp).collect()
    }
}
pub fn write_json<T:Serialize>(path:&Path,value:&T)->Result<(),String>{
    let parent=path.parent().filter(|p|!p.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let tmp=parent.join(format!(".tolerance-{}.tmp",nonce()));
    let result=(||{
        let mut file=fs::OpenOptions::new().create_new(true).write(true).open(&tmp).map_err(|e|e.to_string())?;
        serde_json::to_writer_pretty(&mut file,value).map_err(|e|e.to_string())?;
        file.flush().map_err(|e|e.to_string())?;file.sync_all().map_err(|e|e.to_string())?;drop(file);
        fs::rename(&tmp,path).map_err(|e|e.to_string())
    })();
    if result.is_err(){let _=fs::remove_file(tmp);}result
}
struct CaptureDir(PathBuf);
impl Drop for CaptureDir{fn drop(&mut self){let _=fs::remove_dir_all(&self.0);}}
fn execute(exe:&Path,args:&[std::ffi::OsString])->Result<Vec<u8>,String>{
    // Use files instead of unbounded buffering or a shell. Keep diagnostics capped.
    let path=std::env::temp_dir().join(format!("tolerance-workbench-{}",nonce()));
    fs::create_dir(&path).map_err(|e|e.to_string())?;let dir=CaptureDir(path);
    let out=dir.0.join("stdout");let err=dir.0.join("stderr");
    let output=fs::File::create(&out).map_err(|e|e.to_string())?;let error=fs::File::create(&err).map_err(|e|e.to_string())?;
    let status=Command::new(exe).args(args).stdin(Stdio::null()).stdout(output).stderr(error).status().map_err(|e|e.to_string())?;
    if !status.success(){let mut msg=Vec::new();fs::File::open(err).map_err(|e|e.to_string())?.take(8192).read_to_end(&mut msg).map_err(|e|e.to_string())?;
        return Err(format!("analysis failed {status}: {}",String::from_utf8_lossy(&msg)))}
    let mut bytes=Vec::new();fs::File::open(out).map_err(|e|e.to_string())?.take(MAX_REPORT+1).read_to_end(&mut bytes).map_err(|e|e.to_string())?;
    if bytes.len() as u64>MAX_REPORT{return Err("report exceeds desktop display budget (16 MiB)".into())}Ok(bytes)
}
pub fn run(project:&Project,job:Job)->Result<Report,String>{
    let key=project.document_key.as_ref().ok_or("load geometry before analysis")?;
    let stamps=project.input_stamps(job)?;
    if stamps.get(..3)!=Some(project.geometry_stamps.as_slice()){return Err("geometry changed; reload project geometry".into())}
    let exe=stamp(&project.cli)?;
    let extra=project.jobs.get(&job).map(Vec::as_slice).unwrap_or(&[]);
    let args=job.args(&project.geometry,extra)?;
    let output=execute(&exe.path,&args)?;
    let payload:Value=serde_json::from_slice(&output).map_err(|e|format!("expected JSON analysis report: {e}"))?;
    // Contacts/fits reports deliberately do not include document_key; their
    // exact invocation geometry and input digests still bind provenance.
    if let Some(rev)=payload.get("document_key"){
        if rev.as_str()!=Some(key){return Err("analysis result revision mismatch".into())}
    }else if !matches!(job,Job::Contacts|Job::Fits){return Err("analysis output omitted document revision".into())}
    if project.input_stamps(job)?!=stamps||stamp(&project.cli)?!=exe{return Err("inputs changed during analysis".into())}
    Ok(Report{job,document_key:key.clone(),inputs:stamps,executable:exe,payload})
}
pub fn import_step(project:&Project,step:&Path,output_dir:&Path,revision:&str)->Result<(GeometryFiles,Geometry),String>{
    let (files,g,_)=import_step_traced(project,step,output_dir,revision)?;Ok((files,g))
}
pub fn import_step_traced(project:&Project,step:&Path,output_dir:&Path,revision:&str)->Result<(GeometryFiles,Geometry,NativeOrigin),String>{
    if revision.trim().is_empty()||output_dir.exists(){return Err("explicit revision and new output directory required".into())}
    let step_before=stamp(step)?;let drafton=stamp(&project.drafton)?;let cli=stamp(&project.cli)?;
    let args:Vec<std::ffi::OsString>=vec!["--drafton-step-display".into(),drafton.path.as_os_str().into(),step_before.path.as_os_str().into(),output_dir.as_os_str().into(),revision.into()];
    execute(&cli.path,&args)?;
    if stamp(step)?!=step_before||stamp(&project.drafton)?!=drafton||stamp(&project.cli)?!=cli{return Err("import source or executable modified during import".into())}
    let root=fs::canonicalize(output_dir).map_err(|e|e.to_string())?;
    let files=GeometryFiles{exchange:root.join("exchange.json"),planes:root.join("planar-trim.json"),cylinders:root.join("cylinder-trim.json"),display:Some(root.join("display-mesh.json"))};
    let g=load_geometry(&files)?;
    if stamp(step)?!=step_before||stamp(&project.drafton)?!=drafton||stamp(&project.cli)?!=cli{return Err("import source or executable modified during geometry loading".into())}
    if g.scene.document_key!=revision{return Err("native export revision mismatch".into())}
    let origin=NativeOrigin{document_key:revision.into(),source_step:step_before,drafton_executable:drafton,import_cli:cli,exchange_inputs:g.stamps.clone()};
    Ok((files,g,origin))
}

pub use tolerance_assembly::selected_target::{Annotation, Draft as SelectedDraft};
pub fn selected_target(project:&Project,start:&tolerance_drafton_bridge::exchange::FaceKey,end:&tolerance_drafton_bridge::exchange::FaceKey,reverse:bool,source:&str)->Result<SelectedDraft,String>{
    let g=load_geometry(&project.geometry)?;
    if project.document_key.as_ref()!=Some(&g.scene.document_key)||project.geometry_stamps!=g.stamps{return Err("geometry changed; reload before creating target".into())}
    let draft=tolerance_assembly::selected_target::build(&g.scene,&g.planes,start,end,reverse,source)?;
    if project.geometry.paths().into_iter().map(stamp).collect::<Result<Vec<_>,_>>()?!=g.stamps{return Err("geometry changed during target creation".into())}
    Ok(draft)
}

/// Display-only, per-vertex displacement of a single reported rigid pose.
/// Non-modeled occurrences are explicitly unknown, not assumed fixed.
pub struct PosePartDisplay{pub vertices_mm:Vec<[f64;3]>,pub magnitudes_mm:Vec<f64>}
pub struct PoseDisplay{
    pub parts:Vec<Option<PosePartDisplay>>,pub max_mm:f64,pub min_mm:f64,
    pub posed_parts:usize,pub unmodeled_parts:usize,pub verified:bool,
}
pub fn pose_display(report:&Report,geometry:&Geometry)->Result<PoseDisplay,String>{
    pose_display_at(report,geometry,false)
}
/// Replay phase selection is display only; never a native interference scope.
pub fn pose_display_at(report:&Report,geometry:&Geometry,replay_nominal:bool)->Result<PoseDisplay,String>{
    use tolerance_assembly::finite_position::{self,Pose};
    let payload=match report.job{
        Job::RigidContact|Job::ParametricPose=>&report.payload,
        Job::RigidQuality=>report.payload["worst_measured_margin_pose"].get("rigid_report").ok_or("no verified representative process pose")?,
        Job::ParametricReplay=>{
            let phase=&report.payload[if replay_nominal{"nominal"}else{"case"}];
            if !phase["measurements"].is_array(){return Err("replay phase has no local measurement result".into())}
            phase.get("solution").filter(|v|v["locally_satisfied"].as_bool()==Some(true)).ok_or("replay phase unresolved")?
        },
        _=>return Err("report does not contain a rigid pose".into()),
    };
    if report.document_key!=geometry.scene.document_key||payload["document_key"].as_str()!=Some(report.document_key.as_str()){
        return Err("rigid pose report revision mismatch".into())
    }
    let mesh=geometry.display.as_ref().ok_or("attach Drafton display mesh for displacement preview")?;
    if mesh.document_key!=report.document_key{return Err("display revision mismatch".into())}
    let records=payload["parts"].as_array().ok_or("no pose records")?;
    if records.is_empty()||records.len()>64{return Err("invalid pose record count".into())}
    let mut poses=BTreeMap::new();
    for rec in records{
        let key=rec["occurrence_key"].as_str().ok_or("missing pose occurrence")?;
        if !geometry.scene.faces.iter().any(|f|f.key.occurrence_key==key)&&!geometry.parametric_patches.iter().any(|f|f.key.occurrence_key==key){return Err("unknown pose occurrence".into())}
        let pose:Pose=serde_json::from_value(rec["pose"].clone()).map_err(|e|e.to_string())?;
        finite_position::validate(&pose)?;
        if poses.insert(key,pose).is_some(){return Err("duplicate pose occurrence".into())}
    }
    let mut parts=Vec::with_capacity(mesh.parts.len());let mut max_mm=0.0_f64;let mut min_mm=f64::INFINITY;
    let mut posed_parts=0;let mut unmodeled_parts=0;
    for part in &mesh.parts{
        let Some(pose)=poses.get(part.occurrence_key.as_str())else{parts.push(None);unmodeled_parts+=1;continue};
        let mut vertices=Vec::with_capacity(part.vertices_mm.len());let mut magnitudes=Vec::with_capacity(vertices.capacity());
        for &p in &part.vertices_mm{
            let q=finite_position::transform(p,pose);
            let d:[f64;3]=std::array::from_fn(|j|q[j]-p[j]);let mag=d[0].hypot(d[1]).hypot(d[2]);
            if !mag.is_finite()||q.iter().any(|x|!x.is_finite()||x.abs()>2e12){return Err("pose display coordinate overflow".into())}
            max_mm=max_mm.max(mag);min_mm=min_mm.min(mag);vertices.push(q);magnitudes.push(mag);
        }
        if !vertices.is_empty(){posed_parts+=1;}else{unmodeled_parts+=1}
        parts.push(Some(PosePartDisplay{vertices_mm:vertices,magnitudes_mm:magnitudes}));
    }
    if posed_parts==0||!min_mm.is_finite(){return Err("no posed mesh vertices available".into())}
    Ok(PoseDisplay{parts,max_mm,min_mm,posed_parts,unmodeled_parts,verified:if matches!(report.job,Job::ParametricPose|Job::ParametricReplay){payload["locally_satisfied"].as_bool()==Some(true)}else{payload["verified_nominal_feasible"].as_bool()==Some(true)}})
}

/// Read the exact originally analyzed job input, with before/after stamps.
fn stamped_job_input(project:&Project,report:&Report,index:usize)->Result<Value,String>{
    if !project.report_is_current(report)?{return Err("analysis inputs changed; rerun the source job".into())}
    let source=report.inputs.get(3+index).ok_or("missing stamped job input")?;
    if stamp(&source.path)?!=*source{return Err("job input changed before handoff".into())}
    let value=read_json::<Value>(&source.path,MAX_JSON)?;
    if stamp(&source.path)?!=*source||!project.report_is_current(report)?{return Err("job input changed during handoff".into())}
    Ok(value)
}
/// Prepare a deliberately incomplete engineering review from the exact stamped
/// allocation request, never an automatically approved or edited CAD model.
pub fn prepare_joint_allocation_review(project:&Project,report:&Report,index:usize)->Result<Value,String>{
    if report.job!=Job::FloatingJointAllocation{return Err("source must be joint allocation".into())}
    let input=stamped_job_input(project,report,0)?;
    let d=&report.payload["joint_allocation"];
    let selected=d["options"].as_array().and_then(|a|a.get(index)).ok_or("unknown reviewed allocation option")?;
    let id=selected["id"].as_str().ok_or("missing selected option ID")?;
    if selected["pareto_eligible"].as_bool()!=Some(true)||
        !d["pareto_option_ids"].as_array().is_some_and(|a|a.iter().any(|x|x.as_str()==Some(id))){
        return Err("only proven-eligible Pareto options can prepare a change proposal review".into())
    }
    let policy=&input["allocation"];let q=&input["qualification"];
    let original=policy["options"].as_array().and_then(|a|a.iter().find(|o|o["id"].as_str()==Some(id))).ok_or("missing stamped original option")?;
    let axes=policy["axes"].as_array().ok_or("missing original axis order")?;
    let intervals=original["proposed_intervals"].as_array().ok_or("missing original proposed intervals")?;
    let vars=input["scenario"]["variables"].as_array().ok_or("missing original variable definitions")?;
    if axes.len()!=intervals.len(){return Err("axis and interval count mismatch".into())}
    let mut changes=Vec::new();
    for (axis,bounds) in axes.iter().zip(intervals){
        let id=axis["variable_id"].as_str().ok_or("missing reviewed variable ID")?;
        let var=vars.iter().find(|v|v["id"].as_str()==Some(id)).ok_or("missing original variable")?;
        let lo=var["lower"].as_f64().ok_or("missing original lower bound")?;
        let hi=var["upper"].as_f64().ok_or("missing original upper bound")?;
        let b=bounds.as_array().filter(|a|a.len()==2).ok_or("invalid candidate bounds")?;
        if b[0].as_f64()!=Some(lo)||b[1].as_f64()!=Some(hi){
            changes.push(serde_json::json!({"variable_id":id,"unit":axis["unit"],"expected_original":[lo,hi],
                "proposed":bounds,"independent_engineering_evidence":""}));
        }
    }
    if changes.is_empty(){return Err("selected option does not change original manufacturing bounds".into())}
    let anchor=q["cases"].as_array().filter(|a|a.len()==1).and_then(|a|a.first()).ok_or("missing sole stamped anchor")?;
    let review=serde_json::json!({"expected_document_key":report.document_key,"expected_baseline_option_id":policy["baseline_option_id"],
        "expected_option":original,"expected_axes":axes,"expected_variable_order":q["variable_order"],"expected_anchor":anchor,
        "expected_targets":q["targets"],"expected_pareto_option_ids":d["pareto_option_ids"],"expected_cost_unit":policy["cost_unit"],
        "expected_comparable_cost_scope":policy["comparable_cost_scope"],"expected_maximum_cost":policy["maximum_recurring_cost_per_started_unit"],
        "expected_piecewise_policy":policy["piecewise_policy"],"expected_proof_kind":selected["proof_kind"],
        "reviewer":"","source":"","acknowledge_conditional_not_release":false,
        "requested_revision":{"parent_revision_id":"","proposed_revision_id":"","source":"","changes":changes}});
    Ok(serde_json::json!({"allocation_request":input,"review":review}))
}
/// The draft intentionally carries no accepted fresh anchor or reviewer;
/// users must enter reviewed coordinates explicitly before independent replay.
pub fn prepare_joint_allocation_rebuild(project:&Project,report:&Report)->Result<Value,String>{
    if report.job!=Job::FloatingJointAllocationReview{return Err("source must be joint allocation engineering review".into())}
    let input=stamped_job_input(project,report,0)?;
    let proposal=report.payload.get("proposal").filter(|v|v.is_object()).ok_or("review produced no current change proposal")?;
    if proposal["document_key"].as_str()!=Some(report.document_key.as_str())||
        proposal["revision"]["proposed_revision_id"]!=input["review"]["requested_revision"]["proposed_revision_id"]{
        return Err("stamped proposal identity mismatch".into())
    }
    let revision=proposal["revision"]["proposed_revision_id"].as_str().ok_or("missing proposed revision ID")?;
    let order=&input["allocation_request"]["qualification"]["variable_order"];
    if !order.is_array(){return Err("missing original review variable order".into())}
    // No inferred manufacturing values. A user must explicitly supply all
    // coordinates in the same order, preserving unselected anchor values.
    let rebuilt=serde_json::json!({"reviewer":"","source":"","expected_document_key":report.document_key,
        "expected_proposed_revision_id":revision,"variable_order":order,
        "revised_anchor":{"id":"","values":[]},"acknowledge_not_release":false});
    Ok(serde_json::json!({"review_request":input,"reanalysis":rebuilt}))
}
/// Build an incomplete comparison request from current stamped external
/// records, leaving all economic data and selection thresholds for review.
pub fn prepare_observed_route_options(project:&Project,report:&Report)->Result<Value,String>{
    if report.job!=Job::FloatingObservedCover{return Err("source must be external joint-record cover assessment".into())}
    let input=stamped_job_input(project,report,0)?;
    let rows=input["observations"]["routes"].as_array().ok_or("missing stamped external routes")?;
    let assessed=report.payload["routes"].as_array().ok_or("missing assessed routes")?;
    if rows.len()!=assessed.len()||rows.iter().zip(assessed).any(|(a,b)|a["id"]!=b["id"]){
        return Err("stamped observed route identities changed".into())
    }
    let costs:Vec<_>=rows.iter().map(|r|serde_json::json!({"route_id":r["id"],"recurring_cost_per_started_unit":null,"setup_cost_per_lot":null,"evidence":""})).collect();
    Ok(serde_json::json!({"assessment":input,"comparison":{"reviewer":"","source":"","cost_unit":"","comparable_cost_scope":"",
        "lot_size":null,"baseline_route_id":"","minimum_model_witness_fraction":null,"maximum_unknown_fraction":null,
        "maximum_started_unit_cost":null,"acknowledge_finite_model_records_only":false,"mixed_source_comparability_evidence":null,"costs":costs}}))
}
/// A template is not an approved feedback label. Carry precisely the
/// semantic policy and model identity from the source packet.
pub fn prepare_semantic_round(project:&Project,report:&Report)->Result<Value,String>{
    if report.job!=Job::ParametricReviewPacket{return Err("source must be a semantic review packet".into())}
    let input=stamped_job_input(project,report,0)?;
    let semantic=input["draft"].get("semantic").filter(|v|v.is_object()).ok_or("missing original semantic policy")?;
    let feedback=report.payload.get("feedback_template").filter(|v|v.is_object()).ok_or("missing feedback template")?;
    if feedback["document_key"].as_str()!=Some(report.document_key.as_str()){return Err("feedback revision mismatch".into())}
    let model=stamped_job_input(project,report,1)?;
    if model["model_id"]!=report.payload["model_id"]||model["training_data_id"]!=report.payload["training_data_id"]{
        return Err("review packet model identity mismatch".into())
    }
    Ok(serde_json::json!({"semantic":semantic,"expected_model_id":model["model_id"],
        "expected_training_data_id":model["training_data_id"],"feedback":feedback}))
}
/// Build a replay request from the exact extreme-search input and its
/// controlling probe; never guess variable order or fabricate tolerances.
pub fn prepare_extreme_replay(project:&Project,report:&Report,target_index:usize,maximum:bool)->Result<Value,String>{
    if report.job!=Job::ParametricExtremes{return Err("source must be an extreme search report".into())}
    let input=stamped_job_input(project,report,0)?;
    let model=input.get("model").filter(|v|v.is_object()).ok_or("missing original manufacturing model")?;
    if model["assembly"]["document_key"].as_str()!=Some(report.document_key.as_str()){return Err("extreme model revision mismatch".into())}
    let target=report.payload["targets"].as_array().and_then(|a|a.get(target_index)).ok_or("unknown extreme target")?;
    let extreme=&target[if maximum{"observed_max"}else{"observed_min"}];
    let probe_id=extreme["probe_id"].as_str().ok_or("no resolved controlling probe")?;
    let probe=report.payload["probes"].as_array().and_then(|a|a.iter().find(|p|p["id"].as_str()==Some(probe_id))).ok_or("missing controlling probe")?;
    let variables=model["variables"].as_array().ok_or("missing manufacturing variables")?;
    let order=report.payload["variable_order"].as_array().ok_or("missing extreme variable order")?;
    let values=probe["values"].as_array().ok_or("missing controlling offsets")?;
    if variables.len()!=order.len()||values.len()!=order.len()||probe["values"]!=extreme["variables"]||
        variables.iter().zip(order).any(|(v,id)|&v["id"]!=id){return Err("controlling variable identities changed".into())}
    for (x,v) in values.iter().zip(variables){
        let x=x.as_f64().filter(|v|v.is_finite()).ok_or("invalid controlling offset")?;
        let lo=v["lower"].as_f64().ok_or("missing variable lower bound")?;
        let hi=v["upper"].as_f64().ok_or("missing variable upper bound")?;
        if x<lo||x>hi{return Err("controlling offset outside reviewed interval".into())}
    }
    let observed=probe["measurements"].as_array().ok_or("controlling probe has no measurements")?;
    let targets=model["measurements"].as_array().ok_or("missing model targets")?;
    if observed.len()!=targets.len()||observed.iter().zip(targets).any(|(v,t)|v["id"]!=t["id"]||v["value_mm"].as_f64().is_none()){
        return Err("controlling target identity mismatch".into())
    }
    // Default reproduction difference is intentionally left null. User
    // supplies a numerical comparison tolerance; no design limit is inferred.
    let expected:Vec<_>=observed.iter().map(|v|serde_json::json!({"measurement_id":v["id"],"expected_mm":v["value_mm"],"allowed_difference_mm":null})).collect();
    let hash=report_hash(report)?;
    let warm=input["nominal_warm_start"].as_bool().ok_or("missing original start policy")?;
    Ok(serde_json::json!({"model":model,"replay_id":format!("extreme-replay/{}",&hash[..16]),
        "case_id":if probe_id=="nominal"{"extreme/nominal-replay"}else{probe_id},"values":values,
        "engineering_source":format!("Extreme report SHA-256 {hash}; target {}; {} probe {}",target["measurement_id"],if maximum{"maximum"}else{"minimum"},probe_id),
        "nominal_warm_start":warm,"expected":expected}))
}

/// Stable fingerprint of the reviewed analysis envelope (including inputs).
fn report_hash(r:&Report)->Result<String,String>{
    let bytes=serde_json::to_vec(r).map_err(|e|e.to_string())?;
    Ok(format!("{:x}",Sha256::digest(bytes)))
}
fn verified_origin(project:&Project)->Result<&NativeOrigin,String>{
    let origin=project.native_origin.as_ref().ok_or("reimport STEP through this workbench to establish source provenance")?;
    if project.document_key.as_ref()!=Some(&origin.document_key)||origin.exchange_inputs!=project.geometry_stamps||
        project.geometry.paths().into_iter().map(stamp).collect::<Result<Vec<_>,_>>()?!=origin.exchange_inputs||
        stamp(&origin.source_step.path)?!=origin.source_step||stamp(&project.drafton)?!=origin.drafton_executable{
        return Err("native source, export or Drafton identity changed; reimport required".into())
    }Ok(origin)
}
fn scope_parts(project:&Project,scope:NativeScope)->Result<(Value,Option<String>),String>{
    if scope==NativeScope::Nominal{return Ok((serde_json::json!([]),None))}
    let r=project.report.as_ref().ok_or("run a verified rigid analysis first")?;
    if !project.report_current()?{return Err("analysis inputs changed; rerun before native validation".into())}
    let payload=match (scope,r.job){
        (NativeScope::VerifiedRigid,Job::RigidContact)=>&r.payload,
        (NativeScope::RepresentativeRigidOnly,Job::RigidQuality)=>r.payload["worst_measured_margin_pose"].get("rigid_report").ok_or("no verified representative sample pose")?,
        _=>return Err("native scope requires the matching rigid analysis report".into()),
    };
    if payload["verified_nominal_feasible"].as_bool()!=Some(true)||payload["document_key"].as_str()!=Some(r.document_key.as_str())||
        payload["parts"].as_array().is_none_or(|p|p.is_empty()){
        return Err("selected rigid pose is not verified or has stale revision".into())
    }
    Ok((payload["parts"].clone(),Some(report_hash(r)?)))
}
pub fn run_native_check(project:&Project,scope:NativeScope,threshold:f64,budget:u64)->Result<NativeCheck,String>{
    use tolerance_drafton_bridge::interference;
    let origin=verified_origin(project)?.clone();let(parts,analysis_sha256)=scope_parts(project,scope)?;
    let request=interference::request(&origin.document_key,&format!("native-{}-{}",nonce(),&origin.source_step.sha256[..16]),parts,threshold,budget)?;
    let dir=std::env::temp_dir().join(format!("tolerance-native-check-{}",nonce()));
    fs::create_dir(&dir).map_err(|e|e.to_string())?;let dir=CaptureDir(dir);
    let req=dir.0.join("request.json");let out=dir.0.join("native.json");
    write_json(&req,&request)?;
    let args=vec!["--tolerance-interference".into(),origin.source_step.path.as_os_str().into(),
        origin.document_key.clone().into(),req.as_os_str().into(),out.as_os_str().into()];
    execute(&origin.drafton_executable.path,&args)?;
    let native_report:Value=read_json(&out,MAX_REPORT)?;
    let summary=interference::validate_report(&request,&native_report)?;
    if verified_origin(project)?!=&origin||scope_parts(project,scope)?.1!=analysis_sha256||
        read_json::<Value>(&req,MAX_REPORT)?!=request{return Err("native inputs changed during evaluation".into())}
    Ok(NativeCheck{origin,scope,analysis_sha256,request,native_report,summary})
}
impl Project{
    pub fn native_check_current(&self)->Result<bool,String>{
        let Some(c)=&self.native_check else{return Ok(false)};
        let origin=verified_origin(self)?;
        let (parts,digest)=scope_parts(self,c.scope)?;
        if origin!=&c.origin||digest!=c.analysis_sha256||parts!=c.request["parts"]||c.request["document_key"].as_str()!=Some(origin.document_key.as_str()){
            return Ok(false)
        }
        Ok(tolerance_drafton_bridge::interference::validate_report(&c.request,&c.native_report)?==c.summary)
    }
}
/// Current sources only: stale native checks are not attached as evidence.
pub fn engineering_bundle(project:&Project)->Result<Value,String>{
    let current_analysis=if project.report.is_some()&&project.report_current().unwrap_or(false){project.report.as_ref()}else{None};
    let historical:Vec<_>=project.report_history.iter().filter(|r|project.report_is_current(r).unwrap_or(false)).collect();
    let historical_sha256=historical.iter().map(|r|report_hash(r)).collect::<Result<Vec<_>,_>>()?;
    let stale_history_count=project.report_history.len()-historical.len();
    let gdt_handoff_archives:Vec<_>=current_analysis.into_iter().chain(historical.iter().copied())
        .filter(|r|gdt_handoff::Stage::ALL.iter().any(|s|s.destination()==r.job)).map(gdt_handoff::archive_evidence).collect();
    let native_current=project.native_check_current().unwrap_or(false);
    let native=if native_current{project.native_check.as_ref()}else{None};
    if current_analysis.is_none()&&native.is_none()&&historical.is_empty(){return Err("no current analysis or native check to report".into())}
    let status=match native{
        Some(c) if c.summary.above_threshold_pairs>0=>"native_interference_detected_in_selected_snapshot",
        Some(c) if c.summary.complete_eligible_pair_coverage=>"native_eligible_pair_threshold_screen_complete",
        Some(_)=>"native_coverage_incomplete",
        None=>"no_current_native_interference_evidence",
    };
    Ok(serde_json::json!({"schema_version":1,"title":project.title,"document_key":project.document_key,"geometry_inputs":project.geometry_stamps,
        "analysis":current_analysis,"analysis_sha256":current_analysis.map(report_hash).transpose()?,"historical_analyses":historical,
        "historical_analysis_sha256":historical_sha256,"gdt_handoff_archives":gdt_handoff_archives,"history_stale_omitted_count":stale_history_count,"native_check":native,
        "native_check_stale_omitted":project.native_check.is_some()&&!native_current,
        "analysis_stale_omitted":project.report.is_some()&&current_analysis.is_none(),"status":status,
        "limitations":"Separate analysis and native evidence. Native result is solid-common volume for eligible nominal solids under selected rigid pose; does not apply local manufacturing offsets, detect contact or certify all production outcomes. No automatic engineering approval."}))
}

pub mod project_report;

pub mod catalog;

pub mod guided;

pub mod candidate_review;

pub mod casebook;

pub mod shared_review;

pub mod joint_review;

pub mod gdt_handoff;

pub mod gdt_matrix;

pub mod sensitivity_review;

mod allocation_handoff;

mod quality_handoff;

mod semantic_handoff;

mod knowledge_handoff;

pub mod risk_review;
