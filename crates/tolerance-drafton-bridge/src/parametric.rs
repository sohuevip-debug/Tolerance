//! Exact parametric support from Drafton, not recovered from tessellation.
//! A rectangular UV certificate is a producer assertion, not an independent trim proof.
use super::*;
use super::exchange::{Exchange, ExchangeError, FaceKey, LocalSurface, direction, point_mm};
use serde::{Serialize, Deserialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Patch {
    pub surface: Surface,
    pub u: [f64;2],
    pub v: [f64;2],
    /// Identifies the native rectangular trim verification procedure.
    pub trim_evidence: String,
    pub orientation: i8,
    #[serde(default)]
    pub trim_domain: Option<crate::trim_domain::LinearTrim>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag="kind", rename_all="snake_case", deny_unknown_fields)]
pub enum Surface {
    /// v is signed axial distance (document units), not slant length.
    Cone { origin: [f64;3], axis: [f64;3], x: [f64;3], radius: f64, semi_angle: f64 },
    /// u longitude, v latitude, both radians.
    Sphere { origin: [f64;3], axis: [f64;3], x: [f64;3], radius: f64 },
    /// Ring torus only; u and v radians.
    Torus { origin: [f64;3], axis: [f64;3], x: [f64;3], major: f64, minor: f64 },
    Nurbs { data: crate::nurbs_patch::Nurbs },
}
#[derive(Clone, Debug)]
pub struct WorldPatch {
    pub key: FaceKey,
    pub occt_tshape_id: u64,
    pub geometric_error_mm: f64,
    pub patch: Patch,
    transform: [f64;16],
    scale: f64,
}
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Sample { pub point_mm: [f64;3], pub normal: [f64;3] }
#[derive(Clone,Copy,Debug)]
pub struct Differential { pub sample:Sample,pub du_mm:[f64;3],pub dv_mm:[f64;3] }
/// Uniform bounds on |dP/dparameter| in mm and |dN/dparameter|.
#[derive(Clone, Copy, Debug)]
pub struct Bounds { pub point: [f64;2], pub normal: [f64;2] }

fn mul(a:[f64;3],s:f64)->[f64;3] { a.map(|x|x*s) }
fn add(a:[f64;3],b:[f64;3])->[f64;3] { [a[0]+b[0],a[1]+b[1],a[2]+b[2]] }
fn frame(axis:[f64;3],x:[f64;3])->Result<([f64;3],[f64;3],[f64;3]),GeometryError>{
    let z=unit(axis)?; let x=unit(x)?;
    if dot(z,x).abs()>1e-10 {return Err(GeometryError::InvalidGeometry)}
    let y=unit(cross(z,x))?; let x=cross(y,z);
    Ok((x,y,z))
}
fn positive(x:f64)->bool {x.is_finite() && x>0.0}
impl Patch {
    pub fn validate(&self)->Result<(),GeometryError>{
        let bad=GeometryError::InvalidGeometry;
        if ![self.u,self.v].iter().all(|r|r[0].is_finite()&&r[1].is_finite()&&r[1]>r[0]&&(r[1]-r[0]).is_finite()) ||
            !matches!(self.orientation,-1|1) || self.trim_evidence.trim().is_empty() {return Err(bad)}
        if self.trim_domain.as_ref().is_some_and(|t|!t.validate(self.u,self.v)){return Err(bad)}
        if let Surface::Nurbs{data}=&self.surface {return data.validate(self.u,self.v)}
        if self.u[1]-self.u[0]>std::f64::consts::TAU+1e-10 {return Err(bad)}
        match &self.surface {
            Surface::Cone{origin,axis,x,radius,semi_angle}=>{
                frame(*axis,*x)?;
                if !valid_point(*origin)||!radius.is_finite()||*radius<0.0||
                    !semi_angle.is_finite()||semi_angle.abs()>=std::f64::consts::FRAC_PI_2||
                    !self.v.iter().all(|v|positive(radius+v*semi_angle.tan())) {return Err(bad)}
            }
            Surface::Sphere{origin,axis,x,radius}=>{
                frame(*axis,*x)?;
                if !valid_point(*origin)||!positive(*radius)||self.v[0]<=-std::f64::consts::FRAC_PI_2||
                    self.v[1]>=std::f64::consts::FRAC_PI_2 {return Err(bad)}
            }
            Surface::Nurbs{..}=>return Err(bad),
            Surface::Torus{origin,axis,x,major,minor}=>{
                frame(*axis,*x)?;
                if !valid_point(*origin)||!positive(*minor)||!positive(*major)||major<=minor||
                    !positive(major+minor)||self.v[1]-self.v[0]>std::f64::consts::TAU+1e-10 {return Err(bad)}
            }
        }
        Ok(())
    }
    fn local_sample(&self,u:f64,v:f64)->Result<([f64;3],[f64;3]),GeometryError>{
        if !u.is_finite()||!v.is_finite()||u<self.u[0]||u>self.u[1]||v<self.v[0]||v>self.v[1] {return Err(GeometryError::InvalidGeometry)}
        if let Surface::Nurbs{data}=&self.surface {
            let (p,n)=data.sample(u,v)?;
            return Ok((p,mul(n,self.orientation as f64)))
        }
        let (origin,axis,x)=match &self.surface {
            Surface::Cone{origin,axis,x,..}|Surface::Sphere{origin,axis,x,..}|Surface::Torus{origin,axis,x,..}=>(*origin,*axis,*x),
            Surface::Nurbs{..}=>return Err(GeometryError::InvalidGeometry),
        };
        let (x,y,z)=frame(axis,x)?;
        let radial=add(mul(x,u.cos()),mul(y,u.sin()));
        let (p,n)=match &self.surface {
            Surface::Nurbs{..}=>return Err(GeometryError::InvalidGeometry),
            Surface::Cone{radius,semi_angle,..}=>{
                (add(mul(radial,radius+v*semi_angle.tan()),mul(z,v)),
                 add(mul(radial,semi_angle.cos()),mul(z,-semi_angle.sin())))
            }
            Surface::Sphere{radius,..}=>{
                let n=add(mul(radial,v.cos()),mul(z,v.sin()));
                (mul(n,*radius),n)
            }
            Surface::Torus{major,minor,..}=>{
                (add(mul(radial,major+minor*v.cos()),mul(z,minor*v.sin())),
                 add(mul(radial,v.cos()),mul(z,v.sin())))
            }
        };
        Ok((add(origin,p),mul(n,self.orientation as f64)))
    }
    fn local_bounds(&self)->Bounds{
        match &self.surface {
            Surface::Cone{radius,semi_angle,..}=>Bounds{
                point:[(radius+self.v[0]*semi_angle.tan()).max(radius+self.v[1]*semi_angle.tan()),1.0/semi_angle.cos()],
                normal:[1.0,0.0]},
            Surface::Sphere{radius,..}=>Bounds{point:[*radius,*radius],normal:[1.0,1.0]},
            Surface::Nurbs{data}=>Bounds{point:data.point_derivative_bound(),normal:data.normal_derivative_bound},
            Surface::Torus{major,minor,..}=>Bounds{point:[major+minor,*minor],normal:[1.0,1.0]},
        }
    }
}
impl WorldPatch {
    pub fn sample(&self,u:f64,v:f64)->Result<Sample,GeometryError>{
        let (p,n)=self.patch.local_sample(u,v)?;
        let point_mm=point_mm(&self.transform,p,self.scale);
        let normal=unit(direction(&self.transform,n))?;
        if !valid_point(point_mm) {return Err(GeometryError::InvalidGeometry)}
        Ok(Sample{point_mm,normal})
    }
    /// Exact analytic/rational first parameter derivatives in world mm. The
    /// normal retains native material-side orientation under reflection.
    pub fn differential(&self,u:f64,v:f64)->Result<Differential,GeometryError>{
        let sample=self.sample(u,v)?;
        let (du,dv)=match &self.patch.surface{
            Surface::Nurbs{data}=>{let (_,du,dv)=data.differential(u,v)?;(du,dv)},
            Surface::Cone{axis,x,radius,semi_angle,..}=>{
                let (x,y,z)=frame(*axis,*x)?;
                let radial=add(mul(x,u.cos()),mul(y,u.sin()));
                let tangent=add(mul(x,-u.sin()),mul(y,u.cos()));
                (mul(tangent,radius+v*semi_angle.tan()),add(mul(radial,semi_angle.tan()),z))
            }
            Surface::Sphere{axis,x,radius,..}=>{
                let (x,y,z)=frame(*axis,*x)?;
                let radial=add(mul(x,u.cos()),mul(y,u.sin()));
                let tangent=add(mul(x,-u.sin()),mul(y,u.cos()));
                (mul(tangent,radius*v.cos()),mul(add(mul(radial,-v.sin()),mul(z,v.cos())),*radius))
            }
            Surface::Torus{axis,x,major,minor,..}=>{
                let (x,y,z)=frame(*axis,*x)?;
                let radial=add(mul(x,u.cos()),mul(y,u.sin()));
                let tangent=add(mul(x,-u.sin()),mul(y,u.cos()));
                (mul(tangent,major+minor*v.cos()),mul(add(mul(radial,-v.sin()),mul(z,v.cos())),*minor))
            }
        };
        let du_mm=mul(direction(&self.transform,du),self.scale);let dv_mm=mul(direction(&self.transform,dv),self.scale);
        if !valid_point(du_mm)||!valid_point(dv_mm){return Err(GeometryError::InvalidGeometry)}
        unit(cross(unit(du_mm)?,unit(dv_mm)?))?;
        Ok(Differential{sample,du_mm,dv_mm})
    }
    /// Parametric size variation only, retaining the reviewed UV chart and
    /// occurrence transform; does not regenerate or heal adjacent B-Rep faces.
    pub fn resized(&self,primary_mm:f64,minor_mm:f64)->Result<Self,GeometryError>{
        let mut p=self.clone();
        if !primary_mm.is_finite()||!minor_mm.is_finite(){return Err(GeometryError::InvalidGeometry)}
        if primary_mm==0.0&&minor_mm==0.0{return Ok(p)}
        let a=primary_mm/self.scale;let b=minor_mm/self.scale;
        match &mut p.patch.surface{
            Surface::Cone{radius,..}|Surface::Sphere{radius,..} if minor_mm==0.0=>*radius+=a,
            Surface::Torus{major,minor,..}=>{*major+=a;*minor+=b;},
            _=>return Err(GeometryError::InvalidGeometry),
        }
        p.patch.validate()?;
        Ok(p)
    }
    pub fn bounds(&self)->Bounds{
        let b=self.patch.local_bounds();
        Bounds{point:b.point.map(|x|x*self.scale),normal:b.normal}
    }
}
/// Reuse the same metadata, unit, rigid placement and bijective topology checks
/// as the legacy plane/cylinder exchange. Parametric faces never become fake planes.
pub fn catalog(exchange:&Exchange)->Result<Vec<WorldPatch>,ExchangeError>{
    exchange.validate()?;
    let mut result=Vec::new();
    for occ in &exchange.occurrences {
        if !occ.exact_solid||!occ.complete_topology {continue}
        let scale=occ.scale_to_mm.ok_or_else(||ExchangeError::Geometry{
            occurrence:occ.occurrence_key.clone(),error:GeometryError::UnknownUnits})?;
        for f in &occ.faces {
            if let LocalSurface::Parametric{patch}=&f.surface {
                result.push(WorldPatch{
                    key:FaceKey{occurrence_key:occ.occurrence_key.clone(),geometry_id:occ.geometry_id,topology_id:f.topology_id},
                    occt_tshape_id:f.occt_tshape_id,geometric_error_mm:f.geometry_tolerance*scale,
                    patch:patch.clone(),transform:occ.world_from_local,scale,
                });
            }
        }
    }
    result.sort_by(|a,b|a.key.cmp(&b.key));
    Ok(result)
}
