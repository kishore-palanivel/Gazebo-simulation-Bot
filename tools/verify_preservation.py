#!/usr/bin/env python3
import hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];source=Path('/home/kishore/nidar_airmouse_ws')
before=json.loads((ROOT/'reports/original_before.json').read_text());after={str(p.relative_to(source)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(source.rglob('*')) if p.is_file() and not p.is_symlink()}
changed=[p for p in before if p in after and before[p]!=after[p]];added=sorted(set(after)-set(before));removed=sorted(set(before)-set(after))
result={'original':str(source),'files_checked':len(before),'changed':changed,'added':added,'removed':removed,'unchanged':not(changed or added or removed)}
(ROOT/'reports/preservation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));sys.exit(not result['unchanged'])
