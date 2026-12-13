"""List every 29-bit CAN ID in each route (count, distinct payloads, most common payloads).

Body-bus (B-CAN) traffic arrives as 29-bit IDs when the body-harness gateway forwards it, e.g. the BSI radar 0x12F8BFA7
(opendbc/car/honda/interface.py). Run on the device like extract_can.py.
"""
import os, collections
from openpilot.tools.lib.logreader import LogReader
root="/data/media/0/realdata"
routes=sorted({d.rsplit("--",1)[0] for d in os.listdir(root) if d.count("--")==2})
for r in routes:
  segs=sorted(int(d.rsplit("--",1)[1]) for d in os.listdir(root) if d.startswith(r+"--"))
  cnt=collections.Counter(); pay=collections.defaultdict(collections.Counter); allid=collections.Counter()
  for s in segs:
    f=f"{root}/{r}--{s}/rlog.zst"
    if not os.path.exists(f): continue
    for m in LogReader(f):
      if m.which()!="can": continue
      for c in m.can:
        allid[c.src]+=1
        if c.address>0x7FF:
          k=(c.src,c.address); cnt[k]+=1
          if len(pay[k])<400: pay[k][bytes(c.dat).hex()]+=1
  print("==",r,"frames per bus",dict(allid))
  for k,n in sorted(cnt.items()):
    p=pay[k]; print(f"  bus{k[0]} 0x{k[1]:08X} n={n:6d} distinct={len(p):4d} top={[x for x,_ in p.most_common(2)]}")
