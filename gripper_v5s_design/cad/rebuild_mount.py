"""Manufacturing check and republish only after successful topology checks."""
from mount_check import *
from whole_eda import combine
p=ROOT/'work'/'S01-preflight.stl'
x=stl(tray(),p)
print(x,flush=True)
assert not x['bad_directed_edges']
run()
combine('B')
import gc
gc.collect()
combine('A')
print('complete',flush=True)
