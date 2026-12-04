"""Run a fresh experiment inside the ROS container after sourcing ROS setup."""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('bag',type=Path)
parser.add_argument('output',type=Path)
args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
src=Path(__file__).resolve().parent;out=args.output.resolve()
assert args.bag.is_file()
shutil.copytree(src,out/'source',ignore=shutil.ignore_patterns('__pycache__'))
def run(command,log):
    print('Running',log,flush=True)
    with (out/log).open('w') as stream:subprocess.run(list(map(str,command)),stdout=stream,stderr=subprocess.STDOUT,check=True)
build=Path(tempfile.mkdtemp(prefix='vo-gyro-build-'))
run(['cmake','-S',src,'-B',build,'-DCMAKE_BUILD_TYPE=Release'],'cmake.log')
run(['cmake','--build',build,'-j2'],'build.log')
run([sys.executable,src/'prepare.py',args.bag.resolve(),out],'prepare.log')
run([build/'offline','vo',out],'vo.log')
run([sys.executable,src/'fuse.py',out],'fusion.log')
for variant,trajectory in [('vo_only','vo.csv'),('ekf','ekf.csv')]:
    directory=out/variant;directory.mkdir()
    run([build/'offline','map',out,out/trajectory,directory/'rtabmap.db'],variant+'/mapping.log')
    run(['rtabmap-export','--cloud','--poses','--map','--opt','2','--voxel','.03',
         '--decimation','4','--min_range','.22','--max_range','4','--output','ban_do',
         '--output_dir',directory,directory/'rtabmap.db'],variant+'/export.log')
run([sys.executable,src/'evaluate.py',out],'evaluation.log')
print('Completed:',out,flush=True)
