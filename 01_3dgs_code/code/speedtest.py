import os,time
os.environ['CUDA_VISIBLE_DEVICES']='0'
import torch
print('torch',torch.__version__,flush=True)
import train_3dgs as T
meta,K,frames=T.load_scene()
print('data',meta['frames'],meta['W'],meta['H'],flush=True)
t=time.time(); m,h,uf,tt=T.train('naive',frames,K,meta,iters=20,max_points=8000,seed=0)
print('20iter sec',round(time.time()-t,1),flush=True)
