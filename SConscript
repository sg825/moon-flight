# for module compiling
import os
Import('RTT_ROOT')
from building import *

cwd = GetCurrentDir()
objs = []
list = os.listdir(cwd)

for d in list:
    path = os.path.join(cwd, d)
    for script in ('SConscript', 'Sconscript'):
        if os.path.isfile(os.path.join(path, script)):
            objs += SConscript(os.path.join(d, script))
            break

Return('objs')
