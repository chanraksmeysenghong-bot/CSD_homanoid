import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/mongkul/CSD_humanoid/install/csd_humanoid_perception'
