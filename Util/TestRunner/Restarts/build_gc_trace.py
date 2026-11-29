"""Build the trace producer against an already built release of the match GameController."""
import argparse
from pathlib import Path
import subprocess

p=argparse.ArgumentParser(description=__doc__);p.add_argument('game_controller',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
deps=a.game_controller.resolve()/'target/release/deps';src=Path(__file__).with_name('gc_trace.rs');a.output.parent.mkdir(parents=True,exist_ok=True)
args=['rustc','--edition=2021','-L',f'dependency={deps}',str(src),'-o',str(a.output)]
for name in ('game_controller_core','game_controller_msgs','serde_yaml'):
    files=list(deps.glob('lib'+name+'-*.rlib'))
    if len(files)!=1:p.error(f'expected one build of {name} in {deps}, found {len(files)}')
    args+=['--extern',f'{name}={files[0]}']
err='Missing bytes crate'
for file in deps.glob('libbytes-*.rlib'):
    proc=subprocess.run(args+['--extern',f'bytes={file}'],text=True,stderr=subprocess.PIPE)
    if proc.returncode==0:break
    err=proc.stderr
else:raise SystemExit(err)
