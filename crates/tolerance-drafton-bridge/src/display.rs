//! Display-only placed mesh contract. Never used as exact geometric evidence.
use crate::exchange::{FaceKey,ValidatedScene};
use serde::{Deserialize,Serialize};
use std::collections::BTreeSet;
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct DisplayPart{
    pub occurrence_key:String,pub geometry_id:u64,pub name:String,
    pub vertices_mm:Vec<[f64;3]>,pub triangles:Vec<[usize;3]>,pub analytic_topology_ids:Vec<Option<u64>>,
}
#[derive(Debug,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub struct DisplayMesh{
    pub schema_version:u32,pub document_key:String,pub producer:String,pub units:String,pub display_only:bool,
    pub vertex_count:usize,pub triangle_count:usize,pub mapped_triangle_count:usize,
    pub diagnostics:Vec<String>,pub parts:Vec<DisplayPart>,
}
impl DisplayMesh{
    pub fn validate(&self,scene:&ValidatedScene)->Result<(),String>{
        if self.schema_version!=1||self.document_key!=scene.document_key||self.producer.trim().is_empty()||
            self.units!="mm"||!self.display_only||self.parts.len()>100_000{return Err("display mesh contract/revision mismatch".into())}
        let valid:BTreeSet<_>=scene.faces.iter().map(|f|&f.key).collect();let mut owners=BTreeSet::new();
        let(mut nv,mut nt,mut mapped)=(0usize,0usize,0usize);
        for p in &self.parts{
            if p.occurrence_key.trim().is_empty()||!owners.insert((&p.occurrence_key,p.geometry_id))||
                p.triangles.len()!=p.analytic_topology_ids.len()||p.vertices_mm.iter().flatten().any(|x|!x.is_finite()||x.abs()>1e12)||
                p.triangles.iter().flatten().any(|&i|i>=p.vertices_mm.len()){return Err("invalid placed mesh part".into())}
            nv=nv.saturating_add(p.vertices_mm.len());nt=nt.saturating_add(p.triangles.len());
            if nv>500_000||nt>250_000{return Err("display mesh exceeds preview budget".into())}
            for id in p.analytic_topology_ids.iter().flatten(){
                let key=FaceKey{occurrence_key:p.occurrence_key.clone(),geometry_id:p.geometry_id,topology_id:*id};
                if !valid.contains(&key){return Err("display triangle references an unverified analytic face".into())}mapped+=1;
            }
        }
        if nv!=self.vertex_count||nt!=self.triangle_count||mapped!=self.mapped_triangle_count{return Err("display triangle count mismatch".into())}
        Ok(())
    }
}
