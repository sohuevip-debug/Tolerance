//! Occurrence-level multigraph of geometry-backed ranked relation hypotheses.
//! Graph cycles are not mechanically closed constraints or tolerance equations.
use crate::semantic::RankReport;
use serde::Deserialize;
use serde_json::{json,Value};
use std::collections::{BTreeMap,BTreeSet,VecDeque};
use tolerance_drafton_bridge::exchange::ValidatedScene;

#[derive(Debug,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy{pub max_edges:usize,pub max_cycles:usize,pub max_cycle_length:usize}
struct Union{parent:Vec<usize>,size:Vec<usize>}
impl Union{
    fn new(n:usize)->Self{Self{parent:(0..n).collect(),size:vec![1;n]}}
    fn root(&mut self,mut x:usize)->usize{while self.parent[x]!=x{let p=self.parent[x];self.parent[x]=self.parent[p];x=self.parent[x];}x}
    fn join(&mut self,a:usize,b:usize)->bool{let(mut a,mut b)=(self.root(a),self.root(b));if a==b{return false}if self.size[a]<self.size[b]{std::mem::swap(&mut a,&mut b)}self.parent[b]=a;self.size[a]+=self.size[b];true}
}
pub fn build(scene:&ValidatedScene,rank:&RankReport,p:&Policy,reference_length:f64)->Result<Value,String>{
    if rank.document_key!=scene.document_key||p.max_edges==0||p.max_edges>20_000||rank.candidates.len()>p.max_edges||
        p.max_cycles==0||p.max_cycles>512||p.max_cycle_length<2||p.max_cycle_length>256||
        !reference_length.is_finite()||reference_length<=0.{return Err("network revision or graph budget invalid".into())}
    let mut counts=BTreeMap::<&str,usize>::new();for f in &scene.faces{*counts.entry(f.key.occurrence_key.as_str()).or_default()+=1}
    let names:Vec<_>=counts.keys().copied().collect();if names.is_empty()||names.len()>20_000{return Err("occurrence graph budget exceeded".into())}
    let index:BTreeMap<_,_>=names.iter().enumerate().map(|(i,&x)|(x,i)).collect();
    let mut relations:Vec<_>=rank.candidates.iter().collect();
    relations.sort_by(|a,b|b.raw_score.total_cmp(&a.raw_score).then(a.candidate.a.cmp(&b.candidate.a))
        .then(a.candidate.b.cmp(&b.candidate.b)).then(a.candidate.relation_kind.cmp(&b.candidate.relation_kind)));
    let mut forest=vec![Vec::<(usize,usize)>::new();names.len()];let mut uf=Union::new(names.len());let mut chords=Vec::new();
    let mut edges=Vec::new();let mut mates=Vec::new();let mut seen=BTreeSet::new();let mut accepted=0;
    for (i,r) in relations.iter().enumerate(){
        let a=&r.candidate.a;let b=&r.candidate.b;
        if !r.raw_score.is_finite()||a.occurrence_key==b.occurrence_key||!seen.insert((a.min(b),a.max(b),&r.candidate.relation_kind)){return Err("invalid or duplicate ranked network edge".into())}
        let x=*index.get(a.occurrence_key.as_str()).ok_or("unknown source occurrence")?;
        let y=*index.get(b.occurrence_key.as_str()).ok_or("unknown target occurrence")?;
        let mut tree_edge=false;
        if !r.abstained{
            accepted+=1;tree_edge=uf.join(x,y);
            if tree_edge{forest[x].push((y,i));forest[y].push((x,i));}else{chords.push((x,y,i))}
            if mates.len()<256{
                let kind=match r.candidate.relation_kind.as_str(){"finite_planar_contact"=>"ideal_planar","finite_cylindrical_fit_hole_then_shaft"=>"ideal_cylindrical",_=>return Err("unknown geometric relation category".into())};
                mates.push(json!({"a":a,"b":b,"kind":kind,"confirmed_ideal_bilateral":false}));
            }
        }
        edges.push(json!({"id":i,"a":a,"b":b,"kind":r.candidate.relation_kind,"raw_score":r.raw_score,
            "abstained":r.abstained,"spanning_forest_edge":tree_edge,"requires_engineering_confirmation":true}));
    }
    // Orient each rooted forest once. Every chord closes precisely one
    // fundamental multigraph cycle, including two distinct parallel links.
    let mut parent=vec![usize::MAX;names.len()];let mut parent_edge=vec![usize::MAX;names.len()];let mut depth=vec![0;names.len()];
    let mut component=vec![0;names.len()];let mut components=0;
    for i in 0..names.len(){
        if parent[i]!=usize::MAX{continue}parent[i]=i;component[i]=components;components+=1;
        let mut q=VecDeque::from([i]);
        while let Some(a)=q.pop_front(){for &(b,e) in &forest[a]{if parent[b]==usize::MAX{
            parent[b]=a;parent_edge[b]=e;depth[b]=depth[a]+1;component[b]=component[a];q.push_back(b);
        }}}
    }
    let mut cycles=Vec::new();let mut oversized=0;let chord_count=chords.len();
    for (x,y,chord) in chords{
        if cycles.len()>=p.max_cycles{break}
        let(mut a,mut b)=(x,y);let(mut left,mut right)=(Vec::new(),Vec::new());
        while a!=b{
            if left.len()+right.len()+1>=p.max_cycle_length{break}
            if depth[a]>=depth[b]{left.push((a,parent[a],parent_edge[a]));a=parent[a];}
            else{right.push((parent[b],b,parent_edge[b]));b=parent[b];}
        }
        if a!=b{oversized+=1;continue}
        left.extend(right.into_iter().rev());left.push((y,x,chord));
        let steps:Vec<_>=left.iter().map(|&(from,to,edge)|json!({"edge_id":edge,"from_occurrence":names[from],"to_occurrence":names[to]})).collect();
        cycles.push(json!({"id":cycles.len(),"component":component[x],"steps":steps,"requires_engineering_confirmation":true}));
    }
    let nodes:Vec<_>=names.iter().enumerate().map(|(i,key)|json!({"occurrence_key":key,"analytic_faces":counts[key],"component":component[i]})).collect();
    let mobility=if names.len()<=64&&accepted<=256&&!mates.is_empty(){
        Some(json!({"document_key":scene.document_key,"fixed_occurrences":[],"reference_origin_mm":[0.,0.,0.],
            "reference_length_mm":reference_length,"mates":mates}))
    }else{None};
    let cycle_count=cycles.len();
    Ok(json!({"schema_version":1,"document_key":scene.document_key,"model_id":rank.model_id,"score_semantics":rank.score_semantics,
        "nodes":nodes,"edges":edges,"component_count":components,"accepted_hypotheses":accepted,
        "abstained_hypotheses":relations.len()-accepted,"fundamental_cycle_count":chord_count,"cycles":cycles,
        "cycle_output_incomplete":cycle_count!=chord_count,"oversized_cycles_encountered":oversized,"mobility_template":mobility,
        "status":"ranked_occurrence_multigraph_hypotheses_not_mechanical_closure"}))
}
