//! Versioned Drafton exchange. All input analytic coordinates are in document
//! units, before applying the column-major occurrence transform. Geometry
//! tolerances are reconstruction error, not manufacturing tolerance.
use super::*;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

pub const SCHEMA_VERSION: u32 = 1;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Exchange {
    pub schema_version: u32,
    pub document_key: String,
    pub producer: String,
    pub occurrences: Vec<Occurrence>,
    #[serde(default)]
    pub diagnostics: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Occurrence {
    pub occurrence_key: String,
    pub geometry_id: u64,
    pub scale_to_mm: Option<f64>,
    pub world_from_local: [f64; 16],
    pub exact_solid: bool,
    pub complete_topology: bool,
    pub faces: Vec<LocalFace>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LocalFace {
    pub topology_id: u64,
    pub occt_tshape_id: u64,
    pub geometry_tolerance: f64,
    pub surface: LocalSurface,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum LocalSurface {
    Plane { point: [f64; 3], normal: [f64; 3] },
    Cylinder { axis_point: [f64; 3], axis: [f64; 3], radius: f64 },
    Parametric { patch: crate::parametric::Patch },
    ParametricCandidate { candidate: crate::parametric_candidate::Candidate },
}

#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct FaceKey {
    pub occurrence_key: String,
    pub geometry_id: u64,
    pub topology_id: u64,
}

#[derive(Clone, Debug)]
pub enum AnalyticSurface { Plane(WorldPlane), Cylinder(WorldCylinder) }

#[derive(Clone, Debug)]
pub struct ExactFace {
    pub key: FaceKey,
    pub geometric_error_mm: f64,
    pub surface: AnalyticSurface,
}
#[derive(Debug)]
pub struct ValidatedScene {
    pub document_key: String,
    pub faces: Vec<ExactFace>,
    pub diagnostics: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ExchangeError {
    UnsupportedSchema, InvalidMetadata, DuplicateOccurrence, DuplicateFace,
    Geometry { occurrence: String, error: GeometryError },
}

/// Restrict to rigid transforms (rotation/reflection and translation). A
/// similarity with scale deserves explicit CAD-IR transform policy; don't
/// silently scale both the geometry and units a second time.
fn rigid(m: &[f64; 16]) -> bool {
    if !m.iter().all(|x| x.is_finite()) || m[3].abs()>1e-12 ||
        m[7].abs()>1e-12 || m[11].abs()>1e-12 || (m[15]-1.0).abs()>1e-12 { return false; }
    let a=[m[0],m[1],m[2]];
    let b=[m[4],m[5],m[6]];
    let c=[m[8],m[9],m[10]];
    [a,b,c].iter().all(|v| (dot(*v,*v)-1.0).abs()<=1e-10) &&
        dot(a,b).abs()<=1e-10 && dot(a,c).abs()<=1e-10 && dot(b,c).abs()<=1e-10
}
pub(crate) fn direction(m: &[f64;16], p: [f64;3]) -> [f64;3] {
    [m[0]*p[0]+m[4]*p[1]+m[8]*p[2],m[1]*p[0]+m[5]*p[1]+m[9]*p[2],m[2]*p[0]+m[6]*p[1]+m[10]*p[2]]
}
pub(crate) fn point_mm(m: &[f64;16], p:[f64;3], scale:f64) -> [f64;3] {
    let d=direction(m,p);
    [(d[0]+m[12])*scale,(d[1]+m[13])*scale,(d[2]+m[14])*scale]
}
impl Exchange {
    /// Fail closed for malformed records. Occurrences without exact geometry
    /// are diagnosed and skipped, not converted from display mesh.
    pub fn validate(&self) -> Result<ValidatedScene,ExchangeError> {
        if self.schema_version!=SCHEMA_VERSION {return Err(ExchangeError::UnsupportedSchema)}
        if self.document_key.trim().is_empty() || self.producer.trim().is_empty() {return Err(ExchangeError::InvalidMetadata)}
        let mut occurrences=HashSet::new();
        let mut faces=Vec::new();
        let mut diagnostics=self.diagnostics.clone();
        // A definition may have multiple instances. Mapping must stay consistent.
        let mut per_definition=HashMap::new();
        let mut reverse_definition=HashMap::new();
        for occ in &self.occurrences {
            let error=|error| ExchangeError::Geometry{occurrence:occ.occurrence_key.clone(),error};
            if occ.occurrence_key.trim().is_empty() {return Err(ExchangeError::InvalidMetadata)}
            if !occurrences.insert(&occ.occurrence_key) {return Err(ExchangeError::DuplicateOccurrence)}
            if !occ.exact_solid || !occ.complete_topology {
                diagnostics.push(format!("{}: skipped (no complete exact solid)",occ.occurrence_key));
                continue
            }
            let scale=occ.scale_to_mm.filter(|x|x.is_finite()&&*x>0.0).ok_or_else(||error(GeometryError::UnknownUnits))?;
            if !rigid(&occ.world_from_local) { return Err(error(GeometryError::InvalidTransform)); }
            let mut source_ids=HashSet::new();
            let mut target_ids=HashSet::new();
            for f in &occ.faces {
                if !source_ids.insert(f.topology_id) || !target_ids.insert(f.occt_tshape_id) {return Err(ExchangeError::DuplicateFace)}
                if per_definition.insert((occ.geometry_id,f.topology_id),f.occt_tshape_id).is_some_and(|old|old!=f.occt_tshape_id) ||
                   reverse_definition.insert((occ.geometry_id,f.occt_tshape_id),f.topology_id).is_some_and(|old|old!=f.topology_id) {
                    return Err(error(GeometryError::AmbiguousIdentity));
                }
                let key=FaceKey{occurrence_key:occ.occurrence_key.clone(),geometry_id:occ.geometry_id,topology_id:f.topology_id};
                let witness=GeometryWitness{occurrence_key:key.occurrence_key.clone(),geometry_id:key.geometry_id,source_topology_id:key.topology_id,occt_tshape_id:Some(f.occt_tshape_id)};
                let capability=ExactCapability{exact_brep:true,unambiguous_topology_id:true,scale_to_mm:Some(scale)};
                let tol=f.geometry_tolerance*scale;
                if !tol.is_finite() || tol<0.0 { return Err(error(GeometryError::InvalidGeometry)); }
                let m=&occ.world_from_local;
                let surface=match &f.surface {
                    LocalSurface::Plane{point,normal}=>{
                        let p=point_mm(m,*point,scale);
                        let n=unit(direction(m,*normal)).map_err(error)?;
                        if !valid_point(p) {return Err(error(GeometryError::InvalidGeometry));}
                        AnalyticSurface::Plane(WorldPlane{witness,point_mm:p,normal:n,capability})
                    }
                    LocalSurface::Cylinder{axis_point,axis,radius}=>{
                        let p=point_mm(m,*axis_point,scale);
                        let n=unit(direction(m,*axis)).map_err(error)?;
                        let r=radius*scale;
                        if !valid_point(p)||!r.is_finite()||r<=0.0 {return Err(error(GeometryError::InvalidGeometry));}
                        AnalyticSurface::Cylinder(WorldCylinder{witness,axis_point_mm:p,axis_direction:n,radius_mm:r,capability})
                    }
                    LocalSurface::ParametricCandidate{..}=>{
                        diagnostics.push(format!("{} / {}: native parametric candidate requires review",key.occurrence_key,key.topology_id));
                        continue;
                    }
                    LocalSurface::Parametric{patch}=>{
                        patch.validate().map_err(error)?;
                        diagnostics.push(format!("{} / {}: parametric face reserved for profile solver",key.occurrence_key,key.topology_id));
                        continue;
                    }
                };
                faces.push(ExactFace{key,geometric_error_mm:tol,surface});
            }
        }
        faces.sort_by(|a,b|a.key.cmp(&b.key));
        Ok(ValidatedScene{document_key:self.document_key.clone(),faces,diagnostics})
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample()->Exchange {
        Exchange{schema_version:1,document_key:"fixture".into(),producer:"test".into(),diagnostics:vec![],occurrences:vec![
            Occurrence{occurrence_key:"a".into(),geometry_id:1,scale_to_mm:Some(25.4),
                world_from_local:[0.,1.,0.,0.,-1.,0.,0.,0.,0.,0.,1.,0.,2.,3.,4.,1.],exact_solid:true,
                complete_topology:true,faces:vec![LocalFace{topology_id:10,occt_tshape_id:20,geometry_tolerance:0.001,
                    surface:LocalSurface::Plane{point:[1.,0.,0.],normal:[1.,0.,0.]}}]}]}
    }
    #[test] fn rotation_translation_inch() {
        let s=sample().validate().unwrap();
        let AnalyticSurface::Plane(p)=&s.faces[0].surface else {panic!()};
        assert_eq!(p.normal,[0.,1.,0.]);assert!((p.point_mm[1]-101.6).abs()<1e-10);
        assert!((s.faces[0].geometric_error_mm-0.0254).abs()<1e-10);
    }
    #[test] fn shared_definition_separate_occurrences() {
        let mut input=sample();let mut o=input.occurrences[0].clone();
        o.occurrence_key="b".into();o.world_from_local[12]+=1.;input.occurrences.push(o);
        let s=input.validate().unwrap();assert_eq!(s.faces.len(),2);
        assert_ne!(s.faces[0].key,s.faces[1].key);
    }
    #[test] fn unknown_scale_and_shear_rejected() {
        let mut x=sample();x.occurrences[0].scale_to_mm=None;
        assert!(matches!(x.validate(),Err(ExchangeError::Geometry{error:GeometryError::UnknownUnits,..})));
        x.occurrences[0].scale_to_mm=Some(1.);x.occurrences[0].world_from_local[4]=0.5;
        assert!(matches!(x.validate(),Err(ExchangeError::Geometry{error:GeometryError::InvalidTransform,..})));
    }
    #[test] fn duplicate_reverse_and_mesh() {
        let mut x=sample();let mut f=x.occurrences[0].faces[0].clone();f.topology_id+=1;
        x.occurrences[0].faces.push(f);assert_eq!(x.validate().unwrap_err(),ExchangeError::DuplicateFace);
        x.occurrences[0].exact_solid=false;assert!(x.validate().unwrap().faces.is_empty());
    }
    #[test] fn unsupported_schema() {let mut x=sample();x.schema_version=2;assert_eq!(x.validate().unwrap_err(),ExchangeError::UnsupportedSchema);}
}
