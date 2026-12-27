//! UI classification only; all engines remain in their original crates.
use crate::Job;
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Family { Geometry, Semantic, Chain, Assembly, Gdt, Diagnostics, Quality, Optimization, Review }
impl Family {
    pub const ALL: [Self; 9] = [Self::Geometry, Self::Semantic, Self::Chain, Self::Assembly, Self::Gdt, Self::Diagnostics, Self::Quality, Self::Optimization, Self::Review];
    pub fn label(self) -> &'static str { match self {
        Self::Geometry => "Geometry & targets",
        Self::Semantic => "AI semantic drafts",
        Self::Chain => "Dimension chains & fits",
        Self::Assembly => "Assembly constraints",
        Self::Gdt => "GD&T & patterns",
        Self::Diagnostics => "Sensitivity & diagnostics",
        Self::Quality => "Manufacturing & quality",
        Self::Optimization => "Tolerance optimization",
        Self::Review => "Engineering review",
    }}
    pub fn jobs(self) -> impl Iterator<Item=Job> { Job::ALL.into_iter().filter(move |j| j.family()==self) }
}
impl Job {
    pub fn family(self) -> Family { match self {
        Self::Inspect | Self::Contacts | Self::Fits | Self::ParametricContact | Self::ParametricFeatures | Self::ParametricTargets => Family::Geometry,
        Self::AutoModel | Self::Discover | Self::DraftAxial | Self::DraftRadial | Self::DraftSpatial | Self::ParametricRank | Self::ParametricFeedback | Self::ParametricAutoModel | Self::ParametricReview | Self::ParametricKnowledge | Self::ParametricDatumTargets | Self::ParametricReviewPacket | Self::ParametricReviewRound => Family::Semantic,
        Self::ApprovedAxial | Self::ApprovedRadial | Self::Shared | Self::JointFit | Self::ParametricPropagation | Self::ParametricContribution | Self::ParametricChainGraph | Self::ParametricScenarioEdit => Family::Chain,
        Self::ConstraintAudit | Self::FloatingEnvelope | Self::RigidContact | Self::ParametricConstraints | Self::ParametricPose | Self::FloatingCaseQualification => Family::Assembly,
        Self::Gdt | Self::PatternPosition | Self::ParametricProfile | Self::GroupProfile | Self::ParametricJointGdt | Self::ParametricJointGdtPolicy | Self::ParametricJointPattern | Self::ParametricGdtSpecOptions => Family::Gdt,
        Self::ParametricSensitivity | Self::ParametricPoseDiagnostic | Self::ParametricJointSensitivity | Self::ParametricExtremes | Self::ParametricReplay | Self::FloatingCaseSensitivity | Self::FloatingDatumDiagnostics | Self::FloatingCaseInteractions | Self::FloatingCaseCoalitions | Self::FloatingTargetConflicts => Family::Diagnostics,
        Self::RigidQuality | Self::ParametricQuality | Self::ParametricRisk | Self::ParametricProcessUncertainty | Self::ParametricGdtProcessPlan | Self::ParametricGdtProcessOptions | Self::ParametricGdtObservationIntake | Self::FloatingCaseProcessOptions | Self::FloatingManufacturingProjection | Self::FloatingJointProjection | Self::FloatingObservedCover | Self::FloatingObservedRouteOptions => Family::Quality,
        Self::OptimizeRigid | Self::OptimizeShared | Self::OptimizeJointFit | Self::ParametricAllocation | Self::ParametricRouteAllocation | Self::ParametricContinuousAllocation | Self::ParametricAllocationAdvice | Self::ParametricAllocationCompare | Self::ParametricTradeoffs | Self::FloatingJointAllocation | Self::FloatingAdaptiveProjection | Self::FloatingBoxExpansion | Self::FloatingJointAllocationRebuild | Self::FloatingHighdimensional => Family::Optimization,
        Self::ParametricAllocationReview | Self::ParametricWorkflow | Self::FloatingJointAllocationReview => Family::Review,
    }}
}
