"""Load an extract_can.py dataset with the decoded signals the analysis used (see README.md)."""
import os
import numpy as np, glob
def load(path):
  z=np.load(path); M=z["meta"]; B=z["bytes"].astype(np.int32); C=[tuple(c) for c in z["cols"]]
  idx={c:i for i,c in enumerate(C)}
  def u16(bus,addr,b): return B[:,idx[(bus,addr,b)]]*256+B[:,idx[(bus,addr,b+1)]]
  def s16(bus,addr,b): x=u16(bus,addr,b); return np.where(x>=32768,x-65536,x)
  d=dict(t=M[:,0]-M[0,0],v=M[:,1],a=M[:,2],gasP=M[:,4],brkP=M[:,5],cruise=M[:,6])
  d["rpm"]=u16(1,0x17C,2)                       # POWERTRAIN_DATA.ENGINE_RPM
  d["tq"]=s16(1,0x130,0)                        # GAS_PEDAL_2: bytes 0-1 and 2-3 are identical, wheel torque-like Nm
  d["tq_est"]=d["tq"]; d["tq_req"]=s16(1,0x130,2)
  b4=B[:,idx[(1,0x94,4)]]; d["motor_tq"]=np.where(b4>=128,b4-256,b4)  # 0x94 byte 4 int8: <0 drive, >0 regen
  d["regen"]=u16(1,0x183,0)                     # 0x183 bytes 0-1: regen magnitude, ~0.1 Nm per count
  return d,B,C,idx
ROUTES=sorted(glob.glob(os.path.join(os.environ.get("HYBRID_DATA", "data"), "*.npz")))
