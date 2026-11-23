"""Training-only recovery demonstrations from saved REAL policy deviations.

Uses MuJoCo truth and IK ONLY for the labelled privileged teacher. Never imported
by the policy server or used as an evaluation fallback.
"""
import argparse,hashlib,json
from pathlib import Path
import mujoco,numpy as np
from .corrections import restore
from .spatial_experiment import SpatialSimulation,PROMPTS
from .simulation import SCHEMA,ACTION_NAMES
from .expanded_experiment import merge

def segment(sim,end,seconds):
    start=sim.last_target.copy()
    for alpha in np.linspace(0,1,round(seconds*sim.fps),endpoint=False):
        w=alpha*alpha*(3-2*alpha)
        yield start+w*(end-start)
    yield np.asarray(end).copy()

def recover(sim,support,color):
    # Open before retreating, so a bad edge pinch does not drag the target.
    yield from segment(sim,np.r_[sim.state()[:6],1.],.8)
    tcp=sim.data.site_xpos[sim.tcp_id].copy()
    rotation=sim.data.site_xmat[sim.tcp_id].reshape(3,3).copy()
    retreat=tcp.copy();retreat[2]=max(tcp[2],support+.12)
    yield from segment(sim,np.r_[sim.ik(retreat,rotation=rotation,seed=sim.state()[:6]),1.],1.)
    xy=sim.data.xpos[sim.ids[color],:2].copy()
    for xyz,grip,seconds in [
        ([*xy,support+.12],1.,1.5),
        ([*xy,support+.022],1.,2.),
        ([*xy,support+.022],1.,.4),
        ([*xy,support+.022],0.,1.2),
        ([*xy,support+.022],0.,.6),
        ([*xy,support+.14],0.,2.5),
        ([*xy,support+.14],0.,1.2)]:
        q=sim.ik(xyz,seed=sim.state()[:6])
        yield from segment(sim,np.r_[q,grip],seconds)

def collect(scene,capture_file,original,output,test_file):
    captures=json.loads(capture_file.read_text())
    normal=json.loads((original/'dataset.json').read_text())
    allowed={e['group'] for e in normal['episodes'] if e['split']=='train'}
    test=json.loads(test_file.read_text())
    excluded={tuple(v for c in ('red','blue') for v in e['xy'][c]) for e in test}
    output.mkdir(parents=True,exist_ok=False)
    records=[]
    for index,cap in enumerate(captures):
        saved=cap['saved'];layout=saved['scene'];color=cap['color']
        if layout['split']!='train' or layout['group'] not in allowed:
            raise ValueError('Correction must come from an existing training group')
        if tuple(v for c in ('red','blue') for v in layout['xy'][c]) in excluded:
            raise ValueError('Held-out test cannot provide corrections')
        folder=output/f'episode_{index:05d}';folder.mkdir()
        sim=SpatialSimulation(scene);sim.setup(layout,color)
        sim.object_qadr=sim.model.jnt_qposadr[sim.model.body_jntadr[sim.ids[color]]]
        rows={k:[] for k in ('state','action','timestamp','front','wrist')}
        record=dict(id=index,group=layout['group'],split='train',task=PROMPTS[color],color=color,
                    source='actual_model_failure_expert_takeover',policy=False,
                    trigger=cap['trigger'],source_trial=cap['trial'],scene=layout,
                    snapshot_sha256=hashlib.sha256(json.dumps(saved,sort_keys=True).encode()).hexdigest())
        try:
            record['restore_max_error']=restore(sim,saved)
            held=0;best=0
            for action in recover(sim,layout['support_m'],color):
                rows['state'].append(sim.state());rows['timestamp'].append(sim.data.time)
                for c in ('front','wrist'):rows[c].append(sim.image(c))
                sim.step(action);rows['action'].append(sim.last_target.copy())
                held=held+1 if sim.object_height-layout['support_m']>.075 and len(sim.contacts_for(color))==2 else 0
                best=max(best,held)
            quality=all(np.isfinite(rows[k]).all() for k in ('state','action','timestamp'))
            quality=bool(quality and np.allclose(np.diff(rows['timestamp']),1/30,atol=1e-9))
            record.update(success=bool(held>=30 and quality),physics_success=bool(held>=30),
                          max_held_ticks=best,quality_passed=quality,frames=len(rows['state']),
                          final_height_m=sim.object_height-layout['support_m'])
            for key,data in rows.items():np.save(folder/f'{key}.npy',np.asarray(data))
        except Exception as exc:record.update(success=False,error=str(exc),frames=0)
        finally:sim.close()
        records.append(record)
        (folder/'metadata.json').write_text(json.dumps(record,indent=2))
        (output/'dataset.json').write_text(json.dumps(dict(schema=SCHEMA,fps=30,action_names=ACTION_NAMES,
            episodes=records,explicit_splits=True,source='training_only_targeted_recovery',
            teacher='privileged ground-truth IK; not VLA success'),indent=2))
        print(json.dumps(record),flush=True)
    if not any(e['success'] for e in records):raise RuntimeError('No successful corrections')
    return records

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for n in ('scene','captures','original','output','test'):p.add_argument('--'+n,type=Path,required=True)
    a=p.parse_args();collect(a.scene,a.captures,a.original,a.output,a.test)
