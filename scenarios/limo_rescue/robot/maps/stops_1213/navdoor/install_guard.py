"""Build the compatible door launcher without an extra base pose check."""
from pathlib import Path
folder=Path.home()/'omx_models/OMX_Door_Grasp_ACT_038000_LIMO'
src=(folder/'run.py').read_text()
shell=(folder/'run.sh').read_text()
assert shell.count('$run_dir/run.py')==1
compile(src,'run_checked.py','exec')
(folder/'run_checked.py').write_text(src)
out=folder/'run_checked.sh'
out.write_text(shell.replace('$run_dir/run.py','$run_dir/run_checked.py'))
out.chmod(0o755)
