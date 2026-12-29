"""MID360 low-confidence returns seen repeatedly in the empty near field."""
from pathlib import Path
from scipy.spatial import cKDTree
import numpy as np
def load(path):
 p=np.load(path,allow_pickle=False)
 return {i:(cKDTree(p[p[:,3]==i,:3]),p[p[:,3]==i,4]) for i in range(2,6)}
trees=load(Path(__file__).with_suffix('.npy'))
def recurring(scan,near,ids):
 out=np.zeros(len(scan),dtype=bool)
 for line,(t,frames) in trees.items():
  j=ids[near[ids]==line]
  if len(j):
   groups=t.query_ball_point(scan[j],.015)
   out[j]=[len(set(frames[g]))>=3 for g in groups]
 return out
