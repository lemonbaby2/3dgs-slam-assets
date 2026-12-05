import os,json,time,numpy as np
os.environ['CUDA_VISIBLE_DEVICES']='0'
import train_3dgs as T
HERE=os.path.dirname(os.path.abspath(__file__))
OUT=os.path.join(HERE,'out_large'); os.makedirs(OUT,exist_ok=True)
SEEDS=[0,1,2]; MODES=['naive','dyn-mask','no-dyn-data']; ITERS=250; POINTS=8000
meta,K,frames=T.load_scene()
print('[data]',meta['frames'],'frames',meta['W'],'x',meta['H'],'iters',ITERS,'points',POINTS,flush=True)
KEYS=['psnr_all_mean','psnr_static_mean','psnr_dyn_mean','ssim_mean','ghost_residual_mean']
all_runs={}
t0=time.time()
for seed in SEEDS:
    sdir=os.path.join(OUT,'seed%d'%seed); os.makedirs(sdir,exist_ok=True)
    mf=os.path.join(sdir,'metrics.json')
    if os.path.exists(mf):
        all_runs[seed]=json.load(open(mf,encoding='utf8'))['configs']; print('[skip] seed',seed,flush=True); continue
    runs={}
    for mode in MODES:
        print('[run] seed=%d mode=%s'%(seed,mode),flush=True)
        m,h,uf,tt=T.train(mode,frames,K,meta,iters=ITERS,max_points=POINTS,seed=seed)
        rows,agg=T.evaluate(m,frames,K,meta)
        agg['train_time_s']=round(tt,1); agg['n_gauss']=int(m.means.shape[0])
        runs[mode]=agg
        print('[done]',mode,'static',round(agg['psnr_static_mean'],3),'ghost',round(agg['ghost_residual_mean'],4),flush=True)
    json.dump({'seed':seed,'configs':runs},open(mf,'w',encoding='utf8'),ensure_ascii=False,indent=1)
    all_runs[seed]=runs
# 汇总
stats={}
for mode in MODES:
    stats[mode]={k:{'mean':round(float(np.mean([all_runs[s][mode][k] for s in SEEDS])),4),
                    'std':round(float(np.std([all_runs[s][mode][k] for s in SEEDS])),4),
                    'vals':[round(float(all_runs[s][mode][k]),4) for s in SEEDS]} for k in KEYS}
checks={
 'C1_static_B>A':all(stats['dyn-mask']['psnr_static_mean']['vals'][i]>stats['naive']['psnr_static_mean']['vals'][i] for i in range(3)),
 'C2_ghost_B_lowest':all(stats['dyn-mask']['ghost_residual_mean']['vals'][i]<min(stats['naive']['ghost_residual_mean']['vals'][i],stats['no-dyn-data']['ghost_residual_mean']['vals'][i]) for i in range(3)),
 'C3_ghost_10x':all(stats['naive']['ghost_residual_mean']['vals'][i]/max(stats['dyn-mask']['ghost_residual_mean']['vals'][i],1e-6)>=10 for i in range(3)),
}
summary={'seeds':SEEDS,'iters':ITERS,'init_points':POINTS,'resolution':[meta['W'],meta['H']],'frames':meta['frames'],
         'dataset':'analytic synthetic DYNAMIC (large: 24f 320x240 8000pt)','device':str(T.DEV),
         'stats':stats,'checks':checks,'total_sec':round(time.time()-t0,1)}
json.dump(summary,open(os.path.join(OUT,'summary.json'),'w',encoding='utf8'),ensure_ascii=False,indent=1)
print('[ALL DONE]',round(time.time()-t0,1),'sec','checks',checks,flush=True)
