"""Dump every route in /data/media/0/realdata to /data/backups/ev/<route>.npz for offline CAN correlation.

Run on the device:  cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python <this file>
Each file holds 10 Hz samples:
  meta  [t, vEgo, aEgo, 0 (unused, kept for column order), gasPressed, brakePressed, cruise enabled, engineRpm|0]
  bytes the last-seen raw byte of every message seen at >= ~5 Hz on buses 0-2 (one column per byte)
  cols  (bus, address, byte index) for each column of bytes
"""
import sys, os, numpy as np
from openpilot.tools.lib.logreader import LogReader
root="/data/media/0/realdata"; out="/data/backups/ev"; os.makedirs(out,exist_ok=True)
routes=sorted({d.rsplit("--",1)[0] for d in os.listdir(root) if d.count("--")==2})
for r in routes:
  segs=sorted(int(d.rsplit("--",1)[1]) for d in os.listdir(root) if d.startswith(r+"--"))
  last={}; seen={}; cs=None; rows=[]; byts=[]; nxt=0; keys=None
  for s in segs:
    f=f"{root}/{r}--{s}/rlog.zst"
    if not os.path.exists(f): f=f"{root}/{r}--{s}/rlog"
    if not os.path.exists(f): continue
    try:
      for m in LogReader(f):
        w=m.which(); t=m.logMonoTime
        if w=="can":
          for c in m.can:
            if c.src<3:
              k=(c.src,c.address); last[k]=bytes(c.dat); seen[k]=seen.get(k,0)+1
        elif w=="carState": cs=m.carState
        if cs is not None and t>=nxt and last:
          nxt=t+100_000_000
          rows.append((t/1e9,cs.vEgo,cs.aEgo,0.0,float(cs.gasPressed),float(cs.brakePressed),float(cs.cruiseState.enabled),cs.engineRpm if hasattr(cs,'engineRpm') else 0.0))
          byts.append(dict(last))
    except Exception as e: print("seg err",r,s,e)
  if not rows: continue
  ks=sorted(k for k,n in seen.items() if n>0.5*len(rows))   # >5 Hz-ish messages that persist
  L={k:max(len(b.get(k,b"")) for b in byts) for k in ks}
  B=np.zeros((len(rows),sum(L.values())),np.uint8); col=[]
  for k in ks: col+= [(k[0],k[1],i) for i in range(L[k])]
  for i,b in enumerate(byts):
    j=0
    for k in ks:
      d=b.get(k,b""); B[i,j:j+len(d)]=np.frombuffer(d,np.uint8); j+=L[k]
  np.savez_compressed(f"{out}/{r}.npz",meta=np.array(rows),bytes=B,cols=np.array(col))
  print(r,len(rows),"samples",len(ks),"msgs",B.shape[1],"bytes")
