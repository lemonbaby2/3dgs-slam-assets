import os,time
os.environ['CUDA_VISIBLE_DEVICES']='0'
import train_3dgs as T
meta,K,frames=T.load_scene()
print('[data]',meta['frames'],'frames',meta['W'],'x',meta['H'],'DEV',T.DEV,flush=True)
for mode in ['naive','dyn-mask','no-dyn-data']:
 t=time.time(); m,h,uf,tt=T.train(mode,frames,K,meta,iters=150,max_points=12000,seed=0)
 rows,agg=T.evaluate(m,frames,K,meta)
 print('[probe]',mode,'psnr_static',round(agg['psnr_static_mean'],3),'ghost',round(agg['ghost_residual_mean'],4),'sec',round(time.time()-t,1),flush=True)
print('[DONE]',flush=True)
