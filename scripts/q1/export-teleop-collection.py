#!/usr/bin/env python3
"""Seal locally available PC/strategy/SDK recording files; no SSH or robot writes."""
import argparse,hashlib,json,os
from pathlib import Path

def seal(summary,pc,policy,sdk,destination):
    context=json.loads(summary.read_text())
    if context.get('status')!='complete':raise ValueError('recording did not complete')
    identity=context['collection_id']
    if json.loads((pc/'collection.json').read_text()).get('collection_id')!=identity:raise ValueError('PC collection identity mismatch')
    if not json.loads((pc/'summary.json').read_text()).get('complete'):raise ValueError('PC recording incomplete')
    checks=(pc/'SHA256SUMS').read_text().splitlines()
    if not checks:raise ValueError('PC checksums empty')
    checked=set()
    for line in checks:
        expected,name=line.split('  ',1);checked.add(name)
        if Path(name).name!=name or hashlib.sha256((pc/name).read_bytes()).hexdigest()!=expected:raise ValueError('PC recording checksum mismatch')
    for p in [pc,policy,sdk]:
        if not p.is_dir():raise ValueError('all three local recording directories required')
    if {p.name for p in pc.glob('raw-*.jsonl')} != checked:raise ValueError('PC raw shard checksum coverage mismatch')
    resolved=destination.resolve()
    if any(resolved==p.resolve() or p.resolve() in resolved.parents for p in [pc,policy,sdk]):raise ValueError('destination must be outside source directories')
    destination.mkdir(parents=True,exist_ok=False)
    entries=[]
    for role,source in [('pc',pc),('policy',policy),('sdk',sdk)]:
        count=0
        for file in sorted(source.rglob('*')):
            if file.is_symlink():raise ValueError('recording symlinks are not accepted')
            if not file.is_file():continue
            relative=file.relative_to(source);target=destination/role/relative;target.parent.mkdir(parents=True,exist_ok=True)
            # Snapshot complete JSONL lines up to the size observed at export start.
            size=file.stat().st_size;digest=hashlib.sha256();written=0;tail=False
            with file.open('rb') as inp,target.open('xb') as out:
                remaining=size
                while remaining:
                    if file.suffix=='.jsonl':
                        data=inp.readline(min(remaining,1024*1024+1))
                        if len(data)>1024*1024:raise ValueError('record line too large')
                        if not data.endswith(b'\n'):tail=True;break
                        json.loads(data)
                    else:data=inp.read(min(remaining,1024*1024))
                    if not data:raise ValueError('recording truncated while exporting')
                    remaining-=len(data);out.write(data);digest.update(data);written+=len(data)
                out.flush();os.fsync(out.fileno())
            entries.append({'role':role,'file':str(target.relative_to(destination)),'sha256':digest.hexdigest(),'bytes':written,'source':str(file),'incomplete_tail_excluded':tail});count+=1
        if count==0:raise ValueError(f'{role} recording directory empty')
    (destination/'collection-summary.json').write_text(json.dumps(context,ensure_ascii=False,indent=2)+'\n')
    manifest={'schema':'embodied.teleop.export/v1','collection_id':identity,'dataset_complete':not any(e['incomplete_tail_excluded'] for e in entries),'files':entries,'alignment_quality':'unknown','training_ready':False,'scope':'File integrity snapshot; use binding/source/observation sequences for episode alignment. SDK/policy snapshots may include records outside this episode.'}
    (destination/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    return manifest
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--summary',type=Path,required=True);p.add_argument('--pc-directory',type=Path,required=True);p.add_argument('--policy-directory',type=Path,required=True);p.add_argument('--sdk-directory',type=Path,required=True);p.add_argument('--destination',type=Path,required=True);a=p.parse_args()
    print(json.dumps(seal(a.summary,a.pc_directory,a.policy_directory,a.sdk_directory,a.destination),ensure_ascii=False,indent=2))
