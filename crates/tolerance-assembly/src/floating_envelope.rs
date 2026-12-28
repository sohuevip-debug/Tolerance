//! Explicit bounded floating assembly in the existing nominal ideal-mate
//! Jacobian. Bands are reviewed incremental residuals, not inferred clearance.
use crate::{contact::{self,TrimInput},fit::CylinderTrimInput,mobility::{self,MobilityScenario},relations::{dot,norm,sub}};
use serde::{Deserialize,Serialize};
use std::collections::{BTreeMap,BTreeSet};
use tolerance_core::{bounded_envelope as be,sdt::Variable};
use tolerance_drafton_bridge::exchange::{AnalyticSurface,FaceKey,ValidatedScene};
type V=[f64;3];
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct BodyBounds{
    pub occurrence_key:String,pub source:String,
    pub translation_at_reference_mm:[be::Interval;3],pub rotation_rad:[be::Interval;3],
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Coupling{pub variable_id:String,pub coefficient_per_unit:f64,pub source:String}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Band{
    pub row_id:String,pub rhs_unit:String,pub source:String,pub residual_interval:be::Interval,
    pub couplings:Vec<Coupling>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Measurement{
    pub id:String,pub a:FaceKey,pub b:FaceKey,pub point_a_mm:V,pub point_b_mm:V,
    pub direction_world:V,pub limits_mm:be::Interval,pub source:String,pub confirmed:bool,
    pub direct_effects_mm_per_unit:Vec<Coupling>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct AxisMaterialPolicy{
    pub feature_type:crate::gdt::FeatureType,pub condition:crate::gdt::MaterialCondition,
    pub size_limits_mm:be::Interval,pub source:String,pub confirmed:bool,
    #[serde(default)]pub fixed_nominal_size_confirmed:bool,
    /// Diameter change (not radius change) in mm per shared variable unit.
    pub size_effects_mm_per_unit:Vec<Coupling>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct VirtualGaugePolicy{
    pub source:String,pub confirmed:bool,pub confirmed_radial_full_segment_model:bool,
    /// Optional reviewed physical gauge diameter. None uses theoretical VC.
    #[serde(default)]pub gauge_diameter_mm:Option<f64>,
}
#[derive(Debug,Serialize)]
pub struct GaugeTrace{pub virtual_condition_mm:f64,pub used_gauge_diameter_mm:f64,pub kind:&'static str}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct AxisPosition{
    pub id:String,pub target:FaceKey,pub reference:FaceKey,pub source:String,pub confirmed:bool,
    pub diameter_limit_mm:f64,
    /// Explicitly confirm use of the infinite analytic reference axis as datum.
    pub reference_axis_extension_confirmed:bool,
    /// Optional direct effects per target endpoint and transverse basis component.
    /// Endpoint order follows the validated native trim, not arbitrary CAD order.
    #[serde(default)]pub direct_effects_mm_per_unit:[[Vec<Coupling>;2];2],
    #[serde(default)]pub material:Option<AxisMaterialPolicy>,
    #[serde(default)]pub virtual_gauge:Option<VirtualGaugePolicy>,
    #[serde(default)]pub datum_frame_id:Option<String>,
}
#[derive(Debug,Serialize)]
pub struct AxisTrace{
    pub id:String,pub target_endpoints_mm:[V;2],pub reference_axis_points_mm:[V;2],
    pub radial_basis_world:[V;2],pub nominal_radial_mm:[[f64;2];2],
    pub coefficients_mm_per_unit:[[Vec<f64>;2];2],
    pub geometry_error_sum_mm:f64,pub nominal_size_mm:Option<f64>,pub size_coefficients_mm_per_unit:Option<Vec<f64>>,pub gauge_trace:Option<GaugeTrace>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum SlabKind{
    Parallelism,
    Perpendicularity{zone_normal_world:V},
    Angularity{zone_normal_world:V,acute_plane_angle_rad:f64},
    /// Fixed normal following the target itself. Not minimum-zone flatness.
    FixedNormalForm,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct PlanarSlab{
    pub id:String,pub target:FaceKey,pub reference:FaceKey,pub source:String,pub confirmed:bool,
    pub width_limit_mm:f64,pub zone:SlabKind,
    /// One list per native target vertex, in the original trim order.
    /// Explicit projected height errors (mm per variable unit).
    #[serde(default)]pub vertex_effects_mm_per_unit:Vec<Vec<Coupling>>,
    /// If any vertex effects are present, the reviewer must confirm the
    /// bounded piecewise-affine height field across the entire polygon.
    #[serde(default)]pub affine_height_field_confirmed:bool,
}
#[derive(Debug,Serialize)]
pub struct SlabTrace{
    pub id:String,pub vertices_mm:Vec<V>,pub zone_normal_world:V,
    pub vertex_pairs:Vec<[usize;2]>,pub nominal_differences_mm:Vec<f64>,
    pub pair_coefficients_mm_per_unit:Vec<Vec<f64>>,pub geometry_error_sum_mm:f64,
    pub nominal_required_width_mm:f64,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct PatternMember{
    pub axis_position_id:String,pub lower_diameter_limit_mm:f64,pub apply_material_to_lower:bool,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct CompositePattern{
    pub id:String,pub source:String,pub confirmed:bool,pub members:Vec<PatternMember>,
    pub pivot_world_mm:V,pub shared_translation_uv_mm:[be::Interval;2],pub shared_rotation_rad:be::Interval,
}
#[derive(Debug,Serialize)]
pub struct PatternTrace{
    pub id:String,pub upper_axis_indices:Vec<usize>,pub lower_axis_indices:Vec<usize>,
    pub common_basis_world:[V;2],pub rotation_axis_world:V,pub gauge_column_indices:[usize;3],
    pub lower_coefficients_mm_per_unit:Vec<[[Vec<f64>;2];2]>,
    pub group_index:usize,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Locator{
    pub point_world_mm:V,pub residual_mm:be::Interval,
    #[serde(default)]pub effects_mm_per_unit:Vec<Coupling>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(tag="kind",rename_all="snake_case",deny_unknown_fields)]
pub enum DatumStageModel{
    PlanarLocators{locators:Vec<Locator>},
    CylinderBoundary{condition:crate::gdt::MaterialCondition,boundary_diameter_mm:f64,
        size_limits_mm:be::Interval,fixed_nominal_size_confirmed:bool,size_effects_mm_per_unit:Vec<Coupling>},
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct DatumStage{pub priority:usize,pub face:FaceKey,pub source:String,pub confirmed:bool,pub model:DatumStageModel}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct DatumFramePolicy{
    pub id:String,pub datum_occurrence:String,pub source:String,pub confirmed:bool,
    pub translation_at_reference_mm:[be::Interval;3],pub rotation_rad:[be::Interval;3],pub stages:Vec<DatumStage>,
}
#[derive(Debug,Serialize)]
pub struct DatumFrameTrace{
    pub id:String,pub frame_columns:[usize;6],pub stage_row_indices:Vec<Vec<usize>>,
    pub stage_boundary_indices:Vec<Option<usize>>,pub cumulative_potential_rank:Vec<usize>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct MultiPinGauge{
    pub id:String,pub source:String,pub confirmed:bool,pub axis_position_ids:Vec<String>,
    pub pivot_world_mm:V,pub shared_translation_uv_mm:[be::Interval;2],pub shared_rotation_rad:be::Interval,
}
#[derive(Debug,Serialize)]
pub struct MultiPinTrace{
    pub id:String,pub original_axis_indices:Vec<usize>,pub gauge_axis_indices:Vec<usize>,pub group_index:usize,
    pub common_basis_world:[V;2],pub rotation_axis_world:V,pub gauge_column_indices:[usize;3],
    pub gauge_coefficients_mm_per_unit:Vec<[[Vec<f64>;2];2]>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario{
    pub mobility:MobilityScenario,pub reviewer:String,pub source:String,pub confirmed_linear_model:bool,
    pub body_bounds:Vec<BodyBounds>,pub bands:Vec<Band>,pub variables:Vec<Variable>,
    pub measurements:Vec<Measurement>,#[serde(default)]pub axis_positions:Vec<AxisPosition>,#[serde(default)]pub planar_slabs:Vec<PlanarSlab>,#[serde(default)]pub composite_patterns:Vec<CompositePattern>,#[serde(default)]pub datum_frames:Vec<DatumFramePolicy>,#[serde(default)]pub multi_pin_gauges:Vec<MultiPinGauge>,#[serde(default)]pub cylindrical_fields:Vec<crate::cylinder_field::Field>,#[serde(default)]pub profile_fields:Vec<crate::profile_field::Profile>,pub max_linear_rotation_rad:f64,pub policy:be::Policy,
}
#[derive(Debug,Serialize)]
pub struct Report<'a>{
    pub document_key:String,pub reviewer:&'a str,pub source:&'a str,
    pub constraints:mobility::ConstraintSystem,pub body_bounds:&'a [BodyBounds],
    pub bands:&'a [Band],pub variable_ids:Vec<&'a str>,pub variable_units:Vec<&'a str>,
    pub variable_sources:Vec<&'a str>,pub normalized_domain:Vec<be::Interval>,
    pub constraint_coefficients:Vec<Vec<f64>>,pub normalized_band_intervals:Vec<be::Interval>,
    pub measurements:&'a [Measurement],pub measurement_coefficients:Vec<Vec<f64>>,
    pub axis_positions:&'a [AxisPosition],pub axis_traces:Vec<AxisTrace>,
    pub planar_slabs:&'a [PlanarSlab],pub slab_traces:Vec<SlabTrace>,
    pub composite_patterns:&'a [CompositePattern],pub pattern_traces:Vec<PatternTrace>,
    pub datum_frames:&'a [DatumFramePolicy],pub datum_frame_traces:Vec<DatumFrameTrace>,
    pub multi_pin_gauges:&'a [MultiPinGauge],pub multi_pin_traces:Vec<MultiPinTrace>,
    pub cylindrical_fields:&'a [crate::cylinder_field::Field],pub cylindrical_field_traces:Vec<crate::cylinder_field::Trace>,
    pub profile_fields:&'a [crate::profile_field::Profile],pub profile_field_traces:Vec<crate::profile_field::Trace>,
    pub envelope:be::Report,#[serde(skip_serializing_if="Option::is_none")]pub case_qualification:Option<crate::floating_case_qualification::Report>,
    #[serde(skip_serializing_if="Option::is_none")]pub datum_diagnostics:Option<crate::floating_datum_diagnostics::Report>,#[serde(skip_serializing_if="Option::is_none")]pub target_conflicts:Option<crate::floating_target_conflicts::Report>,#[serde(skip_serializing_if="Option::is_none")]pub manufacturing_projection:Option<crate::floating_manufacturing_projection::Report>,#[serde(skip_serializing_if="Option::is_none")]pub joint_projection:Option<crate::floating_joint_projection::Report>,#[serde(skip_serializing_if="Option::is_none")]pub joint_allocation:Option<crate::floating_joint_allocation::Report>,#[serde(skip_serializing_if="Option::is_none")]pub adaptive_projection:Option<crate::floating_adaptive_projection::Report>,#[serde(skip_serializing_if="Option::is_none")]pub box_expansion:Option<crate::floating_box_expansion::Report>,#[serde(skip_serializing_if="Option::is_none")]pub highdimensional:Option<crate::floating_highdimensional::Report>,pub status:&'static str,pub limitations:&'static str,
}
fn interval(v:be::Interval)->bool{v.0.is_finite()&&v.1.is_finite()&&v.0<=v.1&&v.0.abs().max(v.1.abs())<=1e12}
fn finite(v:V)->bool{v.iter().all(|x|x.is_finite()&&x.abs()<=1e12)}
fn evidence(s:&str)->bool{!s.trim().is_empty()}
pub(crate) fn apply(couplings:&[Coupling],row:&mut [f64],vars:&BTreeMap<&str,usize>,offset:usize,sign:f64,used:&mut BTreeSet<usize>)->Result<(),String>{
    let mut seen=BTreeSet::new();
    for c in couplings{
        let i=*vars.get(c.variable_id.as_str()).ok_or("unknown shared error variable")?;
        if !seen.insert(i)||!evidence(&c.source)||!c.coefficient_per_unit.is_finite()||c.coefficient_per_unit==0.{return Err("invalid variable coupling".into())}
        row[offset+i]=sign*c.coefficient_per_unit;used.insert(i);
    }Ok(())
}
pub fn evaluate<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario)->Result<Report<'a>,String>{
    evaluate_with_cases(scene,planes,cylinders,s,None)
}
pub fn evaluate_with_cases<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:Option<&crate::floating_case_qualification::CaseSet>)->Result<Report<'a>,String>{
    evaluate_with_diagnostics(scene,planes,cylinders,s,qualification,None)
}
pub fn evaluate_with_diagnostics<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:Option<&crate::floating_case_qualification::CaseSet>,diagnostic:Option<&crate::floating_datum_diagnostics::Diagnostic>)->Result<Report<'a>,String>{
    evaluate_internal(scene,planes,cylinders,s,qualification,diagnostic,None,None,None,None,None,None,None)
}
pub fn evaluate_with_target_conflicts<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:&crate::floating_case_qualification::CaseSet,diagnostic:&crate::floating_target_conflicts::Diagnostic)->Result<Report<'a>,String>{
    evaluate_internal(scene,planes,cylinders,s,Some(qualification),None,Some(diagnostic),None,None,None,None,None,None)
}
pub fn evaluate_with_manufacturing_projection<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:&crate::floating_case_qualification::CaseSet,policy:&crate::floating_manufacturing_projection::Policy)->Result<Report<'a>,String>{
    evaluate_internal(scene,planes,cylinders,s,Some(qualification),None,None,Some(policy),None,None,None,None,None)
}
pub fn evaluate_with_joint_projection<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:&crate::floating_case_qualification::CaseSet,policy:&crate::floating_joint_projection::Policy)->Result<Report<'a>,String>{
    evaluate_internal(scene,planes,cylinders,s,Some(qualification),None,None,None,Some(policy),None,None,None,None)
}
pub fn evaluate_with_joint_allocation<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:&crate::floating_case_qualification::CaseSet,policy:&crate::floating_joint_allocation::Policy)->Result<Report<'a>,String>{
    evaluate_internal(scene,planes,cylinders,s,Some(qualification),None,None,None,None,Some(policy),None,None,None)
}
pub fn evaluate_with_adaptive_projection<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:&crate::floating_case_qualification::CaseSet,policy:&crate::floating_adaptive_projection::Policy)->Result<Report<'a>,String>{
    evaluate_internal(scene,planes,cylinders,s,Some(qualification),None,None,None,None,None,Some(policy),None,None)
}
pub fn evaluate_with_box_expansion<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:&crate::floating_case_qualification::CaseSet,policy:&crate::floating_box_expansion::Policy)->Result<Report<'a>,String>{
    evaluate_internal(scene,planes,cylinders,s,Some(qualification),None,None,None,None,None,None,Some(policy),None)
}
pub fn evaluate_with_highdimensional<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:&crate::floating_case_qualification::CaseSet,policy:&crate::floating_highdimensional::Policy)->Result<Report<'a>,String>{
    evaluate_internal(scene,planes,cylinders,s,Some(qualification),None,None,None,None,None,None,None,Some(policy))
}
fn evaluate_internal<'a>(scene:&ValidatedScene,planes:&TrimInput,cylinders:&CylinderTrimInput,s:&'a Scenario,qualification:Option<&crate::floating_case_qualification::CaseSet>,diagnostic:Option<&crate::floating_datum_diagnostics::Diagnostic>,target_diagnostic:Option<&crate::floating_target_conflicts::Diagnostic>,projection:Option<&crate::floating_manufacturing_projection::Policy>,joint_projection_policy:Option<&crate::floating_joint_projection::Policy>,joint_allocation_policy:Option<&crate::floating_joint_allocation::Policy>,adaptive_policy:Option<&crate::floating_adaptive_projection::Policy>,expansion_policy:Option<&crate::floating_box_expansion::Policy>,highdimensional_policy:Option<&crate::floating_highdimensional::Policy>)->Result<Report<'a>,String>{
    if diagnostic.is_some()&&qualification.is_none(){return Err("datum diagnostics require fixed-case qualification".into())}
    if !s.confirmed_linear_model||!evidence(&s.reviewer)||!evidence(&s.source)||(s.measurements.is_empty()&&s.axis_positions.is_empty()&&s.planar_slabs.is_empty()&&s.datum_frames.is_empty()&&s.cylindrical_fields.is_empty()&&s.profile_fields.is_empty())||s.datum_frames.len()>4||s.multi_pin_gauges.len()>4||s.planar_slabs.len()>16||s.composite_patterns.len()>4||s.axis_positions.len()>16||s.measurements.len()+4*s.axis_positions.len()>64||
        s.variables.len()>128||!s.max_linear_rotation_rad.is_finite()||s.max_linear_rotation_rad<=0.||s.max_linear_rotation_rad>0.1{
        return Err("missing reviewed bounded linear assembly model".into())
    }
    let system=mobility::system(scene,planes,cylinders,&s.mobility)?;
    let d=system.free_occurrences.len()*6;let base_n=d+s.variables.len();let datum_start=base_n+3*s.composite_patterns.len();let pin_start=datum_start+6*s.datum_frames.len();let n=pin_start+3*s.multi_pin_gauges.len();
    if n>192||system.rows.len()>256{return Err("bounded assembly model exceeds 192 variables or 256 mate rows".into())}
    let len=system.reference_length_mm;
    let bodies:BTreeMap<_,_>=system.free_occurrences.iter().enumerate().map(|(i,k)|(k.as_str(),i)).collect();
    let body_specs:BTreeMap<_,_>=s.body_bounds.iter().map(|b|(b.occurrence_key.as_str(),b)).collect();
    if body_specs.len()!=s.body_bounds.len()||body_specs.len()!=bodies.len(){return Err("explicit bounds required for each free body".into())}
    let mut domain=Vec::new();
    for k in &system.free_occurrences{
        let b=body_specs.get(k.as_str()).ok_or("missing free occurrence bounds")?;
        if !evidence(&b.source)||b.translation_at_reference_mm.iter().chain(&b.rotation_rad).any(|&v|!interval(v))||
            norm(b.rotation_rad.map(|v|v.0.abs().max(v.1.abs())))>s.max_linear_rotation_rad{
            return Err("body bounds exceed reviewed small-rotation domain".into())
        }
        domain.extend(b.translation_at_reference_mm.map(|v|be::Interval(v.0/len,v.1/len)));
        domain.extend_from_slice(&b.rotation_rad);
    }
    let vars:BTreeMap<_,_>=s.variables.iter().enumerate().map(|(i,v)|(v.id.as_str(),i)).collect();
    if vars.len()!=s.variables.len()||s.variables.iter().any(|v|!evidence(&v.id)||!evidence(&v.unit)||!evidence(&v.source)||!interval(be::Interval(v.lower,v.upper))){
        return Err("invalid explicit variable domain".into())
    }
    domain.extend(s.variables.iter().map(|v|be::Interval(v.lower,v.upper)));
    for p in &s.composite_patterns{
        if !p.confirmed||!evidence(&p.id)||!evidence(&p.source)||!finite(p.pivot_world_mm)||p.members.len()<2||p.members.len()>8||
            p.shared_translation_uv_mm.iter().any(|&v|!interval(v))||!interval(p.shared_rotation_rad)||
            p.shared_rotation_rad.0.abs().max(p.shared_rotation_rad.1.abs())>s.max_linear_rotation_rad{return Err("invalid reviewed common pattern pose domain".into())}
        domain.extend_from_slice(&p.shared_translation_uv_mm);domain.push(p.shared_rotation_rad);
    }
    let mut frame_index=BTreeMap::new();
    for (i,f) in s.datum_frames.iter().enumerate(){
        if !f.confirmed||!evidence(&f.id)||!evidence(&f.source)||!evidence(&f.datum_occurrence)||f.stages.is_empty()||f.stages.len()>3||
            frame_index.insert(f.id.as_str(),(datum_start+6*i,f.datum_occurrence.as_str())).is_some()||
            f.translation_at_reference_mm.iter().chain(&f.rotation_rad).any(|&b|!interval(b))||
            norm(f.rotation_rad.map(|v|v.0.abs().max(v.1.abs())))>s.max_linear_rotation_rad{
            return Err("invalid reviewed ordered datum frame".into())
        }
        domain.extend(f.translation_at_reference_mm.map(|b|be::Interval(b.0/len,b.1/len)));domain.extend_from_slice(&f.rotation_rad);
    }
    for g in &s.multi_pin_gauges{
        if !g.confirmed||!evidence(&g.id)||!evidence(&g.source)||!finite(g.pivot_world_mm)||!(2..=8).contains(&g.axis_position_ids.len())||
            g.shared_translation_uv_mm.iter().any(|&b|!interval(b))||!interval(g.shared_rotation_rad)||
            g.shared_rotation_rad.0.abs().max(g.shared_rotation_rad.1.abs())>s.max_linear_rotation_rad{return Err("invalid reviewed common multi-pin pose".into())}
        domain.extend_from_slice(&g.shared_translation_uv_mm);domain.push(g.shared_rotation_rad);
    }
    let bands:BTreeMap<_,_>=s.bands.iter().map(|b|(b.row_id.as_str(),b)).collect();
    if bands.len()!=s.bands.len()||bands.len()!=system.rows.len(){return Err("exactly one reviewed band per mate row required".into())}
    let mut rows=Vec::new();let mut used=BTreeSet::new();
    for (desc,a) in system.rows.iter().zip(&system.normalized_jacobian){
        let b=bands.get(desc.id.as_str()).ok_or("missing mate row band")?;
        if b.rhs_unit!=desc.rhs_unit||!evidence(&b.source)||!interval(b.residual_interval){
            return Err("mate band provenance or unit mismatch".into())
        }
        let unit=if desc.rhs_unit=="mm"{len}else{1.};
        let mut r=a.clone();r.resize(n,0.);
        apply(&b.couplings,&mut r,&vars,d,-1./unit,&mut used)?;
        rows.push(be::Constraint{coefficients:r,allowed:be::Interval(b.residual_interval.0/unit,b.residual_interval.1/unit)});
    }
    let faces:BTreeMap<_,_>=scene.faces.iter().map(|f|(&f.key,f)).collect();
    let trims:BTreeMap<_,_>=planes.planar_patches.iter().filter(|p|p.exact_single_convex_loop).map(|p|(&p.face,p)).collect();
    let mut ids=BTreeSet::new();let mut probes=Vec::new();
    let mut datum_zones=Vec::new();let mut datum_frame_traces=Vec::new();
    if !s.datum_frames.is_empty(){
        let (validated,_)=crate::fit::validated_bands(scene,cylinders)?;
        let by_key:BTreeMap<_,_>=validated.iter().map(|b|(&b.p.face,b)).collect();
        for f in &s.datum_frames{
            if !ids.insert(&f.id){return Err("duplicate datum frame id".into())}
            let (column,_)=frame_index[f.id.as_str()];
            let body=bodies.get(f.datum_occurrence.as_str()).copied();
            if body.is_none()&&!s.mobility.fixed_occurrences.contains(&f.datum_occurrence){return Err("unmodeled datum occurrence".into())}
            let relative_row=|p:V,dir:V|->Vec<f64>{
                let mut row=vec![0.;n];let moment=mobility::cross(sub(p,system.reference_origin_mm),dir);
                for j in 0..3{
                    row[column+j]=-len*dir[j];row[column+3+j]=-moment[j];
                    if let Some(b)=body{row[6*b+j]+=len*dir[j];row[6*b+3+j]+=moment[j];}
                }row
            };
            let mut stage_rows=Vec::new();let mut stage_boundaries=Vec::new();let mut ranks=Vec::new();let mut potential=Vec::new();let mut seen=BTreeSet::new();
            for (i,stage) in f.stages.iter().enumerate(){
                if stage.priority!=i+1||!stage.confirmed||!evidence(&stage.source)||stage.face.occurrence_key!=f.datum_occurrence||!seen.insert(&stage.face){
                    return Err("datum stages require ordered unique reviewed features on one occurrence".into())
                }
                let face=faces.get(&stage.face).ok_or("unknown datum feature")?;
                let mut indices=Vec::new();let mut boundary=None;
                match &stage.model{
                    DatumStageModel::PlanarLocators{locators}=>{
                        let AnalyticSurface::Plane(plane)=&face.surface else{return Err("planar locator requires exact plane".into())};
                        let patch=trims.get(&stage.face).ok_or("datum plane lacks finite convex trim")?;
                        if locators.is_empty()||locators.len()>3||patch.vertices_mm.len()<3{return Err("invalid datum locator count / trim".into())}
                        let (u,v)=contact::basis(plane.normal).ok_or("invalid datum plane basis")?;
                        let poly=contact::checked_polygon(contact::project(&patch.vertices_mm,patch.vertices_mm[0],u,v))?;
                        for loc in locators{
                            let p=loc.point_world_mm;let dir=plane.normal;
                            if !finite(p)||!interval(loc.residual_mm)||dot(sub(p,plane.point_mm),dir).abs()>face.geometric_error_mm.max(1e-9){return Err("datum locator off support".into())}
                            let xy=contact::project(&[p],patch.vertices_mm[0],u,v)[0];
                            for j in 0..poly.len(){let a=poly[j];let b=poly[(j+1)%poly.len()];
                                if (b[0]-a[0])*(xy[1]-a[1])-(b[1]-a[1])*(xy[0]-a[0])<0.{return Err("datum locator outside finite trim".into())}
                            }
                            let mut row=relative_row(p,dir);potential.push(row[column..column+6].to_vec());
                            apply(&loc.effects_mm_per_unit,&mut row,&vars,d,1.,&mut used)?;
                            indices.push(rows.len());rows.push(be::Constraint{coefficients:row,allowed:loc.residual_mm});
                        }
                    }
                    DatumStageModel::CylinderBoundary{condition,boundary_diameter_mm,size_limits_mm,fixed_nominal_size_confirmed,size_effects_mm_per_unit}=>{
                        let b=by_key.get(&stage.face).ok_or("datum cylinder requires full finite band")?;
                        if !boundary_diameter_mm.is_finite()||*boundary_diameter_mm<=0.||!interval(*size_limits_mm)||size_limits_mm.0<=0.||
                            (size_effects_mm_per_unit.is_empty()!=*fixed_nominal_size_confirmed){return Err("missing reviewed datum boundary diameter or size model".into())}
                        let axis=b.c.axis_direction;let (u,v)=contact::basis(axis).ok_or("invalid datum cylinder basis")?;
                        let dirs=[u,v];
                        let stations=std::array::from_fn(|i|std::array::from_fn(|j|{
                            let p=b.p.axis_endpoints_mm[i];let t=dot(sub(p,b.c.axis_point_mm),axis);
                            let p=std::array::from_fn(|k|b.c.axis_point_mm[k]+t*axis[k]);
                            let row=relative_row(p,dirs[j]);potential.push(row[column..column+6].to_vec());
                            be::Affine{coefficients:row,nominal:0.}
                        }));
                        let mut size=vec![0.;n];apply(size_effects_mm_per_unit,&mut size,&vars,d,1.,&mut used)?;
                        use crate::{fit::MaterialSide,gdt::MaterialCondition};
                        let actual_contains_boundary=matches!((b.p.material_side,*condition),
                            (MaterialSide::OutsideRadius,MaterialCondition::Maximum)|(MaterialSide::InsideRadius,MaterialCondition::Minimum));
                        boundary=Some(datum_zones.len());
                        datum_zones.push(be::AxisZone{stations,diameter_limit_mm:0.,material:Some(be::AxisMaterial{
                            size:be::Affine{coefficients:size,nominal:2.*b.c.radius_mm},size_limits_mm:*size_limits_mm,bonus_from_lower:true}),
                            gauge:Some(be::AxisGauge{diameter_mm:*boundary_diameter_mm,internal_target:actual_contains_boundary})});
                    }
                }
                stage_rows.push(indices);stage_boundaries.push(boundary);ranks.push(mobility::rank(&potential)?);
            }
            datum_frame_traces.push(DatumFrameTrace{id:f.id.clone(),frame_columns:std::array::from_fn(|j|column+j),
                stage_row_indices:stage_rows,stage_boundary_indices:stage_boundaries,cumulative_potential_rank:ranks});
        }
    }
    for q in &s.measurements{
        if !q.confirmed||!evidence(&q.id)||!ids.insert(&q.id)||!evidence(&q.source)||q.a==q.b||!interval(q.limits_mm)||
            !finite(q.direction_world)||(norm(q.direction_world)-1.).abs()>1e-10{return Err("invalid reviewed planar probe".into())}
        let mut row=vec![0.;n];
        for (key,p,sign) in [(&q.a,q.point_a_mm,-1.),(&q.b,q.point_b_mm,1.)]{
            if !finite(p){return Err("invalid measurement point".into())}
            let face=faces.get(key).ok_or("unknown probe FaceKey")?;
            let AnalyticSurface::Plane(plane)=&face.surface else{return Err("probe requires planar B-Rep face".into())};
            let patch=trims.get(key).ok_or("probe requires finite exact convex trim")?;
            if patch.vertices_mm.len()<3||dot(sub(p,plane.point_mm),plane.normal).abs()>face.geometric_error_mm.max(1e-9){
                return Err("probe outside plane support".into())
            }
            let (u,v)=contact::basis(plane.normal).ok_or("invalid probe basis")?;
            let poly=contact::checked_polygon(contact::project(&patch.vertices_mm,patch.vertices_mm[0],u,v))?;
            let xy=contact::project(&[p],patch.vertices_mm[0],u,v)[0];
            for i in 0..poly.len(){let a=poly[i];let b=poly[(i+1)%poly.len()];
                let cross=(b[0]-a[0])*(xy[1]-a[1])-(b[1]-a[1])*(xy[0]-a[0]);
                if !cross.is_finite()||cross<0.{return Err("probe outside finite trim".into())}
            }
            if let Some(&i)=bodies.get(key.occurrence_key.as_str()){
                let moment=mobility::cross(sub(p,system.reference_origin_mm),q.direction_world);
                for j in 0..3{row[6*i+j]+=sign*len*q.direction_world[j];row[6*i+3+j]+=sign*moment[j];}
            }else if !s.mobility.fixed_occurrences.contains(&key.occurrence_key){return Err("unmodeled probe occurrence".into())}
        }
        apply(&q.direct_effects_mm_per_unit,&mut row,&vars,d,1.,&mut used)?;
        probes.push(be::Probe{coefficients:row,nominal:dot(sub(q.point_b_mm,q.point_a_mm),q.direction_world),limits:q.limits_mm});
    }
    let mut zones=Vec::new();let mut axis_traces=Vec::new();
    if !s.axis_positions.is_empty(){
        let (validated,_)=crate::fit::validated_bands(scene,cylinders)?;
        let by_key:BTreeMap<_,_>=validated.iter().map(|b|(&b.p.face,b)).collect();
        for q in &s.axis_positions{
            if !q.confirmed||!q.reference_axis_extension_confirmed||!evidence(&q.id)||!ids.insert(&q.id)||!evidence(&q.source)||
                q.target==q.reference||!q.diameter_limit_mm.is_finite()||q.diameter_limit_mm<0.{
                return Err("invalid reviewed axis position check".into())
            }
            let target=by_key.get(&q.target).ok_or("axis position requires full finite target cylinder")?;
            let reference=by_key.get(&q.reference).ok_or("axis position requires full finite reference cylinder")?;
            let frame=q.datum_frame_id.as_ref().map(|id|frame_index.get(id.as_str()).copied().ok_or("unknown axis datum frame")).transpose()?;
            if frame.is_some_and(|(_,occ)|occ!=q.reference.occurrence_key.as_str()){return Err("axis nominal reference must be on the selected datum occurrence".into())}
            let error_sum=target.error+reference.error;if !error_sum.is_finite(){return Err("axis geometry error overflow".into())}
            let axis=reference.c.axis_direction;
            let (u,v)=contact::basis(axis).ok_or("invalid reference radial basis")?;
            let directions=[u,v];
            // Use exact analytic axis at the two trim stations, rather than
            // treating slightly off-axis exported trim witnesses as the axis.
            let endpoints=target.p.axis_endpoints_mm.map(|p|{
                let t=dot(sub(p,target.c.axis_point_mm),target.c.axis_direction);
                std::array::from_fn(|j|target.c.axis_point_mm[j]+t*target.c.axis_direction[j])
            });
            let reference_points=endpoints.map(|p|{
                let t=dot(sub(p,reference.c.axis_point_mm),axis);
                std::array::from_fn(|j|reference.c.axis_point_mm[j]+t*axis[j])
            });
            if endpoints.iter().chain(&reference_points).any(|&p|!finite(p)){return Err("axis endpoint overflow".into())}
            let mut stations:[[be::Affine;2];2]=std::array::from_fn(|_|std::array::from_fn(|_|be::Affine{coefficients:vec![0.;n],nominal:0.}));
            for i in 0..2{
                let p=endpoints[i];
                for (k,direction) in directions.iter().copied().enumerate(){
                    let c=&mut stations[i][k];
                    c.nominal=dot(sub(p,reference_points[i]),direction);
                    // Derivative in the rotating reference frame:
                    // d/dt (R_ref^T (p_target - p_ref)). The reference
                    // rotation acts at the target world point, including
                    // rotation of the datum transverse basis itself.
                    for (key,sign) in [(&q.target,1.),(&q.reference,-1.)]{
                        if sign<0.{if let Some((column,_))=frame{
                            let moment=mobility::cross(sub(p,system.reference_origin_mm),direction);
                            for j in 0..3{c.coefficients[column+j]-=len*direction[j];c.coefficients[column+3+j]-=moment[j];}continue
                        }}
                        if let Some(&body)=bodies.get(key.occurrence_key.as_str()){
                            let moment=mobility::cross(sub(p,system.reference_origin_mm),direction);
                            for j in 0..3{c.coefficients[6*body+j]+=sign*len*direction[j];c.coefficients[6*body+3+j]+=sign*moment[j];}
                        }else if !s.mobility.fixed_occurrences.contains(&key.occurrence_key){return Err("unmodeled axis occurrence".into())}
                    }
                    apply(&q.direct_effects_mm_per_unit[i][k],&mut c.coefficients,&vars,d,1.,&mut used)?;
                }
            }
            let material=if let Some(m)=&q.material{
                use crate::gdt::{FeatureType,MaterialCondition};
                use crate::fit::MaterialSide;
                if !m.confirmed||!evidence(&m.source)||!interval(m.size_limits_mm)||m.size_limits_mm.0<=0.||
                    (m.size_effects_mm_per_unit.is_empty()!=m.fixed_nominal_size_confirmed){
                    return Err("material condition requires reviewed size limits and explicit diameter effects or fixed-size confirmation".into())
                }
                let side_matches=matches!((m.feature_type,target.p.material_side),
                    (FeatureType::Internal,MaterialSide::OutsideRadius)|(FeatureType::External,MaterialSide::InsideRadius));
                if !side_matches{return Err("material feature type disagrees with native cylinder material side".into())}
                let bonus_from_lower=matches!((m.feature_type,m.condition),
                    (FeatureType::Internal,MaterialCondition::Maximum)|(FeatureType::External,MaterialCondition::Minimum));
                let mut coefficients=vec![0.;n];apply(&m.size_effects_mm_per_unit,&mut coefficients,&vars,d,1.,&mut used)?;
                Some(be::AxisMaterial{size:be::Affine{coefficients,nominal:2.*target.c.radius_mm},
                    size_limits_mm:m.size_limits_mm,bonus_from_lower})
            }else{None};
            let (gauge,gauge_trace)=if let Some(g)=&q.virtual_gauge{
                use crate::gdt::{FeatureType,MaterialCondition};
                let m=q.material.as_ref().ok_or("virtual gauge requires reviewed MMC size model")?;
                if !g.confirmed||!g.confirmed_radial_full_segment_model||!evidence(&g.source)||!matches!(m.condition,MaterialCondition::Maximum){
                    return Err("virtual gauge requires reviewed MMC and full-segment radial-only model".into())
                }
                let internal=matches!(m.feature_type,FeatureType::Internal);
                let vc=if internal{m.size_limits_mm.0-q.diameter_limit_mm}else{m.size_limits_mm.1+q.diameter_limit_mm};
                let diameter=g.gauge_diameter_mm.unwrap_or(vc);
                if !vc.is_finite()||vc<=0.||!diameter.is_finite()||diameter<=0.||diameter>1e12{return Err("invalid virtual condition / gauge diameter".into())}
                (Some(be::AxisGauge{diameter_mm:diameter,internal_target:internal}),Some(GaugeTrace{virtual_condition_mm:vc,used_gauge_diameter_mm:diameter,
                    kind:if internal{"ideal_pin_gauge"}else{"ideal_ring_gauge"}}))
            }else{(None,None)};
            axis_traces.push(AxisTrace{id:q.id.clone(),target_endpoints_mm:endpoints,reference_axis_points_mm:reference_points,
                radial_basis_world:directions,nominal_radial_mm:std::array::from_fn(|i|std::array::from_fn(|j|stations[i][j].nominal)),
                coefficients_mm_per_unit:std::array::from_fn(|i|std::array::from_fn(|j|stations[i][j].coefficients.clone())),
                geometry_error_sum_mm:error_sum,nominal_size_mm:material.as_ref().map(|m|m.size.nominal),
                size_coefficients_mm_per_unit:material.as_ref().map(|m|m.size.coefficients.clone()),gauge_trace});
            zones.push(be::AxisZone{stations,diameter_limit_mm:q.diameter_limit_mm,material,gauge});
        }
    }
    let mut slabs=Vec::new();let mut slab_traces=Vec::new();let mut pair_count=0usize;
    for q in &s.planar_slabs{
        if !q.confirmed||!evidence(&q.id)||!ids.insert(&q.id)||!evidence(&q.source)||!q.width_limit_mm.is_finite()||q.width_limit_mm<0.{
            return Err("invalid reviewed planar slab check".into())
        }
        let t=faces.get(&q.target).ok_or("unknown slab target plane")?;
        let r=faces.get(&q.reference).ok_or("unknown slab reference plane")?;
        let (AnalyticSurface::Plane(tplane),AnalyticSurface::Plane(rplane))=(&t.surface,&r.surface) else{return Err("planar slab requires exact analytic planes".into())};
        let form=matches!(&q.zone,SlabKind::FixedNormalForm);
        if form!=(q.target==q.reference){return Err("fixed-normal form requires target as reference; orientation requires distinct planes".into())}
        let normal=match &q.zone{
            SlabKind::Parallelism=>rplane.normal,
            SlabKind::Perpendicularity{zone_normal_world}=>{
                if !finite(*zone_normal_world)||(norm(*zone_normal_world)-1.).abs()>1e-10||dot(*zone_normal_world,rplane.normal).abs()>1e-9{
                    return Err("perpendicularity requires explicit unit zone normal transverse to datum normal".into())
                }*zone_normal_world
            }
            SlabKind::Angularity{zone_normal_world,acute_plane_angle_rad}=>{
                if !finite(*zone_normal_world)||(norm(*zone_normal_world)-1.).abs()>1e-10||!acute_plane_angle_rad.is_finite()||
                    *acute_plane_angle_rad<=0.||*acute_plane_angle_rad>=std::f64::consts::FRAC_PI_2||
                    (dot(*zone_normal_world,rplane.normal).abs()-acute_plane_angle_rad.cos()).abs()>1e-9{
                    return Err("angularity requires reviewed acute angle and matching unit zone normal".into())
                }*zone_normal_world
            }
            SlabKind::FixedNormalForm=>tplane.normal,
        };
        if !finite(normal)||(norm(normal)-1.).abs()>1e-10{return Err("invalid slab zone direction".into())}
        let patch=trims.get(&q.target).ok_or("slab requires finite exact convex target trim")?;
        let count=patch.vertices_mm.len();
        if !(3..=64).contains(&count){return Err("unsupported slab polygon vertex count".into())}
        pair_count=pair_count.saturating_add(count*(count-1)/2);
        if pair_count>4096{return Err("planar slab pair budget exceeded; no trim vertices silently omitted".into())}
        if !q.vertex_effects_mm_per_unit.is_empty()&&(!q.affine_height_field_confirmed||q.vertex_effects_mm_per_unit.len()!=count){
            return Err("vertex form effects require reviewed complete affine height field and native vertex order".into())
        }
        if form&&q.vertex_effects_mm_per_unit.iter().all(Vec::is_empty){return Err("fixed-normal form requires explicit vertex variation; rigid geometry alone cannot infer flatness".into())}
        let err=t.geometric_error_mm+if form{0.}else{r.geometric_error_mm};
        if !err.is_finite()||err<0.{return Err("invalid slab geometry error".into())}
        // Project the trim witnesses onto the nominal analytic target plane.
        // The reconstruction error is tracked separately, not treated as form.
        let mut vertices=Vec::new();let mut vertex_coefficients=Vec::new();
        for (i,&p) in patch.vertices_mm.iter().enumerate(){
            let h=dot(sub(p,tplane.point_mm),tplane.normal);
            if !finite(p)||!h.is_finite()||h.abs()>t.geometric_error_mm.max(1e-9){return Err("slab vertex off support".into())}
            let v:V=std::array::from_fn(|j|p[j]-h*tplane.normal[j]);
            if !finite(v){return Err("projected slab vertex overflow".into())}
            vertices.push(v);
            let mut coefficients=vec![0.;s.variables.len()];
            if let Some(effects)=q.vertex_effects_mm_per_unit.get(i){apply(effects,&mut coefficients,&vars,0,1.,&mut used)?;}
            vertex_coefficients.push(coefficients);
        }
        let (u,v)=contact::basis(tplane.normal).ok_or("invalid slab support basis")?;
        contact::checked_polygon(contact::project(&vertices,vertices[0],u,v))?;
        // Common translations cancel in the floating slab. Relative angular
        // coefficients include rotation of the reference zone normal.
        for key in [&q.target,&q.reference]{
            if !bodies.contains_key(key.occurrence_key.as_str())&&!s.mobility.fixed_occurrences.contains(&key.occurrence_key){
                return Err("unmodeled slab occurrence".into())
            }
        }
        let mut differences=Vec::new();let mut pairs=Vec::new();let mut nominal_width=0.0_f64;
        for i in 0..count{for j in i+1..count{
            let delta=sub(vertices[j],vertices[i]);let nominal=dot(delta,normal);
            if !nominal.is_finite(){return Err("slab nominal width overflow".into())}
            nominal_width=nominal_width.max(nominal.abs());
            let mut coefficients=vec![0.;n];
            let moment=mobility::cross(delta,normal);
            for (key,sign) in [(&q.target,1.),(&q.reference,-1.)]{
                if let Some(&body)=bodies.get(key.occurrence_key.as_str()){
                    for k in 0..3{coefficients[6*body+3+k]+=sign*moment[k];}
                }
            }
            for k in 0..s.variables.len(){coefficients[d+k]=vertex_coefficients[j][k]-vertex_coefficients[i][k];}
            pairs.push([i,j]);differences.push(be::Affine{coefficients,nominal});
        }}
        slab_traces.push(SlabTrace{id:q.id.clone(),vertices_mm:vertices,zone_normal_world:normal,vertex_pairs:pairs,
            nominal_differences_mm:differences.iter().map(|c|c.nominal).collect(),
            pair_coefficients_mm_per_unit:differences.iter().map(|c|c.coefficients.clone()).collect(),
            geometry_error_sum_mm:err,nominal_required_width_mm:nominal_width});
        slabs.push(be::SlabZone{differences,width_limit_mm:q.width_limit_mm});
    }
    let mut groups=Vec::new();let mut pattern_traces=Vec::new();let mut used_axis=BTreeSet::new();
    if !s.composite_patterns.is_empty(){
        let (validated,_)=crate::fit::validated_bands(scene,cylinders)?;
        let by_key:BTreeMap<_,_>=validated.iter().map(|b|(&b.p.face,b)).collect();
        let by_id:BTreeMap<_,_>=s.axis_positions.iter().enumerate().map(|(i,a)|(a.id.as_str(),i)).collect();
        for (pi,p) in s.composite_patterns.iter().enumerate(){
            if !ids.insert(&p.id){return Err("duplicate composite pattern id".into())}
            let mut upper=Vec::new();let mut lower=Vec::new();let mut coefficients=Vec::new();
            let mut targets=BTreeSet::new();let mut references=BTreeSet::new();
            let first=*by_id.get(p.members[0].axis_position_id.as_str()).ok_or("unknown upper axis id")?;
            let first_q=&s.axis_positions[first];
            let first_ref=by_key.get(&first_q.reference).ok_or("missing first reference cylinder")?;
            let axis=first_ref.c.axis_direction;
            let (u,v)=contact::basis(axis).ok_or("invalid common pattern basis")?;
            let gauge=[base_n+3*pi,base_n+3*pi+1,base_n+3*pi+2];
            let mut centers=Vec::<V>::new();let mut target_centers=Vec::<V>::new();
            for member in &p.members{
                let i=*by_id.get(member.axis_position_id.as_str()).ok_or("unknown upper axis id")?;
                let q=&s.axis_positions[i];
                if !used_axis.insert(i)||!targets.insert(&q.target)||!references.insert(&q.reference)||
                    q.target.occurrence_key!=first_q.target.occurrence_key||q.reference.occurrence_key!=first_q.reference.occurrence_key||
                    !member.lower_diameter_limit_mm.is_finite()||member.lower_diameter_limit_mm<0.||member.lower_diameter_limit_mm>q.diameter_limit_mm{
                    return Err("composite pattern needs distinct reviewed axis pairs between common occurrences and a tighter lower limit".into())
                }
                let t=by_key.get(&q.target).ok_or("missing pattern target cylinder")?;
                let r=by_key.get(&q.reference).ok_or("missing pattern reference cylinder")?;
                if t.p.material_side!=crate::fit::MaterialSide::OutsideRadius||norm(mobility::cross(axis,r.c.axis_direction))>1e-10||
                    norm(mobility::cross(axis,t.c.axis_direction))>1e-10{
                    return Err("pattern requires parallel internal target cylinders and parallel reference axes".into())
                }
                let qcenter=r.c.axis_point_mm;
                if centers.iter().any(|&c|norm(mobility::cross(sub(c,qcenter),axis))<=1e-5){return Err("coincident reference axes are not distinct pattern members".into())}
                centers.push(qcenter);
                if target_centers.iter().any(|&c|norm(mobility::cross(sub(c,t.c.axis_point_mm),axis))<=1e-5){return Err("coincident target axes are not distinct pattern members".into())}
                target_centers.push(t.c.axis_point_mm);
                let mut z=zones[i].clone();
                z.gauge=None; // an independently reviewed physical gauge is not the movable lower tolerance frame
                if member.apply_material_to_lower&&z.material.is_none(){return Err("lower material allowance requires upper reviewed material policy".into())}
                if !member.apply_material_to_lower{z.material=None;}
                z.diameter_limit_mm=member.lower_diameter_limit_mm;
                let trace=&axis_traces[i];
                for station in 0..2{
                    let arm=sub(trace.reference_axis_points_mm[station],p.pivot_world_mm);
                    let motion=mobility::cross(axis,arm);
                    for k in 0..2{
                        let dir=trace.radial_basis_world[k];let c=&mut z.stations[station][k].coefficients;
                        c[gauge[0]]=-dot(u,dir);c[gauge[1]]=-dot(v,dir);c[gauge[2]]=-dot(motion,dir);
                    }
                }
                coefficients.push(std::array::from_fn(|j|std::array::from_fn(|k|z.stations[j][k].coefficients.clone())));
                upper.push(i);lower.push(zones.len());zones.push(z);
            }
            let mut joint=upper.clone();joint.extend_from_slice(&lower);
            let group_index=groups.len();groups.push(be::AxisGroup{axis_indices:joint,gauge_only:false});
            pattern_traces.push(PatternTrace{id:p.id.clone(),upper_axis_indices:upper,lower_axis_indices:lower,
                common_basis_world:[u,v],rotation_axis_world:axis,gauge_column_indices:gauge,lower_coefficients_mm_per_unit:coefficients,group_index});
        }
    }
    let mut multi_pin_traces=Vec::new();
    if !s.multi_pin_gauges.is_empty(){
        let (validated,_)=crate::fit::validated_bands(scene,cylinders)?;
        let by_key:BTreeMap<_,_>=validated.iter().map(|b|(&b.p.face,b)).collect();
        let by_id:BTreeMap<_,_>=s.axis_positions.iter().enumerate().map(|(i,a)|(a.id.as_str(),i)).collect();
        for (gi,g) in s.multi_pin_gauges.iter().enumerate(){
            if !ids.insert(&g.id){return Err("duplicate multi-pin gauge id".into())}
            let first=*by_id.get(g.axis_position_ids[0].as_str()).ok_or("unknown gauge axis")?;
            let q0=&s.axis_positions[first];
            let ref0=by_key.get(&q0.reference).ok_or("missing multi-pin reference")?;
            let axis=ref0.c.axis_direction;let (u,v)=contact::basis(axis).ok_or("invalid gauge plate basis")?;
            let columns=[pin_start+3*gi,pin_start+3*gi+1,pin_start+3*gi+2];
            let mut members=Vec::new();let mut added=Vec::new();let mut traces=Vec::new();
            let mut seen_targets=BTreeSet::new();let mut seen_references=BTreeSet::new();let mut centers=Vec::<(V,f64)>::new();
            let mut target_centers=Vec::<V>::new();
            for id in &g.axis_position_ids{
                let i=*by_id.get(id.as_str()).ok_or("unknown gauge axis")?;
                let q=&s.axis_positions[i];
                let t=by_key.get(&q.target).ok_or("missing pin target")?;
                let r=by_key.get(&q.reference).ok_or("missing pin reference")?;
                let mut z=zones[i].clone();
                let pin=z.gauge.as_ref().ok_or("multi-pin member needs reviewed virtual pin gauge")?;
                if !pin.internal_target||q.target.occurrence_key!=q0.target.occurrence_key||q.reference.occurrence_key!=q0.reference.occurrence_key||
                    q.datum_frame_id!=q0.datum_frame_id||!seen_targets.insert(&q.target)||!seen_references.insert(&q.reference)||
                    norm(mobility::cross(axis,t.c.axis_direction))>1e-10||norm(mobility::cross(axis,r.c.axis_direction))>1e-10{
                    return Err("multi-pin gauge needs unique parallel internal features and one reference occurrence/frame".into())
                }
                for &(c,diameter) in &centers{
                    if norm(mobility::cross(sub(c,r.c.axis_point_mm),axis))<=(diameter+pin.diameter_mm)*0.5{
                        return Err("nominal parallel pins overlap or touch; no valid distinct plate gauge".into())
                    }
                }
                if target_centers.iter().any(|&c|norm(mobility::cross(sub(c,t.c.axis_point_mm),axis))<=1e-5){return Err("duplicate target hole axis".into())}
                centers.push((r.c.axis_point_mm,pin.diameter_mm));target_centers.push(t.c.axis_point_mm);
                let trace=&axis_traces[i];
                for j in 0..2{
                    let arm=sub(trace.reference_axis_points_mm[j],g.pivot_world_mm);let motion=mobility::cross(axis,arm);
                    for k in 0..2{
                        let dir=trace.radial_basis_world[k];let c=&mut z.stations[j][k].coefficients;
                        c[columns[0]]=-dot(u,dir);c[columns[1]]=-dot(v,dir);c[columns[2]]=-dot(motion,dir);
                    }
                }
                traces.push(std::array::from_fn(|j|std::array::from_fn(|k|z.stations[j][k].coefficients.clone())));
                members.push(i);added.push(zones.len());zones.push(z);
            }
            let group_index=groups.len();groups.push(be::AxisGroup{axis_indices:added.clone(),gauge_only:true});
            multi_pin_traces.push(MultiPinTrace{id:g.id.clone(),original_axis_indices:members,gauge_axis_indices:added,
                group_index,common_basis_world:[u,v],rotation_axis_world:axis,gauge_column_indices:columns,gauge_coefficients_mm_per_unit:traces});
        }
    }
    let mut field_ids:BTreeSet<String>=ids.iter().map(|x|x.to_string()).collect();
    let cylindrical_field_traces=crate::cylinder_field::append(scene,cylinders,&s.cylindrical_fields,&domain,&vars,d,&mut field_ids,&mut used,&mut slabs,&mut zones)?;
    let mut profile_field_traces=crate::profile_field::append(scene,planes,cylinders,&s.profile_fields,&domain,&vars,d,&mut used,&mut field_ids,&bodies,&s.mobility.fixed_occurrences,&frame_index,system.reference_origin_mm,len,&mut probes)?;
    if used.len()!=vars.len(){return Err("unused explicit error variable".into())}
    let datum_offset=zones.len();let required:Vec<_>=(datum_offset..datum_offset+datum_zones.len()).collect();zones.extend(datum_zones);
    for t in &mut datum_frame_traces{for index in t.stage_boundary_indices.iter_mut().flatten(){*index+=datum_offset;}}
    let context=crate::floating_case_qualification::Context{
        scenario:s,system:&system,domain:&domain,rows:&rows,probes:&probes,zones:&zones,slabs:&slabs,groups:&groups,required:&required,
        frames:&datum_frame_traces,patterns:&pattern_traces,pins:&multi_pin_traces,cylinder_fields:&cylindrical_field_traces,profile_fields:&profile_field_traces};
    let case_qualification=qualification.map(|q|crate::floating_case_qualification::evaluate(&context,q)).transpose()?;
    let datum_diagnostics=match (diagnostic,qualification,case_qualification.as_ref()){
        (Some(r),Some(q),Some(base))=>Some(crate::floating_datum_diagnostics::diagnose(&context,q,base,r)?),
        (None,_,_)=>None,
        _=>return Err("missing fixed-case baseline for datum diagnostics".into()),
    };
    let target_conflicts=match (target_diagnostic,qualification,case_qualification.as_ref()){
        (Some(r),Some(q),Some(base))=>Some(crate::floating_target_conflicts::diagnose(&context,q,base,r)?),
        (None,_,_)=>None,
        _=>return Err("missing fixed-case baseline for target conflict diagnosis".into()),
    };
    let manufacturing_projection=match (projection,qualification,case_qualification.as_ref()){
        (Some(r),Some(q),Some(base))=>Some(crate::floating_manufacturing_projection::project(&context,q,base,r)?),
        (None,_,_)=>None,
        _=>return Err("missing reviewed baseline for manufacturing projection".into()),
    };
    let joint_projection=match (joint_projection_policy,qualification,case_qualification.as_ref()){
        (Some(r),Some(q),Some(base))=>Some(crate::floating_joint_projection::project(&context,q,base,r)?),
        (None,_,_)=>None,
        _=>return Err("missing baseline for joint manufacturing projection".into()),
    };
    let joint_allocation=match (joint_allocation_policy,qualification,case_qualification.as_ref()){
        (Some(r),Some(q),Some(base))=>Some(crate::floating_joint_allocation::screen(&context,q,base,r)?),
        (None,_,_)=>None,
        _=>return Err("missing reviewed baseline for joint allocation".into()),
    };
    let adaptive_projection=match (adaptive_policy,qualification,case_qualification.as_ref()){
        (Some(r),Some(q),Some(base))=>Some(crate::floating_adaptive_projection::project(&context,q,base,r)?),
        (None,_,_)=>None,
        _=>return Err("missing reviewed baseline for adaptive projection".into()),
    };
    let box_expansion=match (expansion_policy,qualification,case_qualification.as_ref()){
        (Some(r),Some(q),Some(base))=>Some(crate::floating_box_expansion::expand(&context,q,base,r)?),
        (None,_,_)=>None,
        _=>return Err("missing reviewed baseline for box expansion".into()),
    };
    let highdimensional=match (highdimensional_policy,qualification,case_qualification.as_ref()){
        (Some(r),Some(q),Some(base))=>Some(crate::floating_highdimensional::screen(&context,q,base,r)?),
        (None,_,_)=>None,
        _=>return Err("missing reviewed baseline for high-dimensional screen".into()),
    };
    let envelope=be::evaluate_with_boundaries(&domain,&rows,&probes,&zones,&slabs,&groups,&required,s.policy)?;
    crate::profile_field::finish(&mut profile_field_traces,&envelope)?;
    Ok(Report{document_key:scene.document_key.clone(),reviewer:&s.reviewer,source:&s.source,constraints:system,
        body_bounds:&s.body_bounds,bands:&s.bands,variable_ids:s.variables.iter().map(|v|v.id.as_str()).collect(),
        variable_units:s.variables.iter().map(|v|v.unit.as_str()).collect(),variable_sources:s.variables.iter().map(|v|v.source.as_str()).collect(),
        normalized_domain:domain,constraint_coefficients:rows.iter().map(|r|r.coefficients.clone()).collect(),
        normalized_band_intervals:rows.iter().map(|r|r.allowed).collect(),measurements:&s.measurements,
        measurement_coefficients:probes.iter().take(s.measurements.len()).map(|q|q.coefficients.clone()).collect(),axis_positions:&s.axis_positions,axis_traces,planar_slabs:&s.planar_slabs,slab_traces,composite_patterns:&s.composite_patterns,pattern_traces,datum_frames:&s.datum_frames,datum_frame_traces,multi_pin_gauges:&s.multi_pin_gauges,multi_pin_traces,cylindrical_fields:&s.cylindrical_fields,cylindrical_field_traces,profile_fields:&s.profile_fields,profile_field_traces,envelope,case_qualification,datum_diagnostics,target_conflicts,manufacturing_projection,joint_projection,joint_allocation,adaptive_projection,box_expansion,highdimensional,
        status:"reviewed_bounded_first_order_floating_assembly",
        limitations:"Bands describe linear incremental mate residuals around the exported nominal geometry, not exact nonlinear unilateral contact or clearance. Bounds enclose the assembled numerical linear model only. Midpoint witnesses are not finite contact poses. Axis diameter is the centered linear radial zone along the finite analytic segment, not full measured GD&T or datum mobility. Optional material allowance uses a reviewed affine size model and B-Rep material side; out-of-size features never receive a joint pass. Direct station effects assume affine interpolation along the segment. Slab width is a floating fixed-direction zone across all convex trim vertices; explicit form effects assume a reviewed piecewise-affine height field. Fixed-normal form is not minimum-zone flatness. Geometry error is reported, not incorporated into the bounds. Composite patterns evaluate existence of one common adjustable planar zone pose with all upper/lower axes; a joint witness is not universal per-manufacturing-state adjustable feasibility or full composite GD&T. Optional MMC gauge estimates transverse radial containment of ideal constant-diameter cylinders over the modeled finite segment; not tilted-section geometry, axial insertion, whole-solid obstruction, actual gauge manufacturing or a physical composite plate gauge. Multi-pin groups check one shared ideal transverse pin pose only; drawing-size acceptance, insertion path and full plate/body obstruction are separate. Ordered datum stages are simultaneous ideal locator bands and radial containment constraints; reported rank is potential, not locked DOF or standards-priority seating. LMB is an inverse ideal containment model, not a physical LMB gauge. Cylindrical form fields require explicit periodic bilinear radial interpolation and separate derived-axis offsets; fixed nominal-axis form envelopes are not minimum-zone inspection. Profile fields model corresponding signed normal displacement of nominal analytic support, with reviewed interpolation and cylindrical angular remainder, not closest-surface or arbitrary NURBS profile certification. No probability, full-solid interference, elasticity or automatic engineering approval."})
}
