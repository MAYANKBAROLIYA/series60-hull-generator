import sys,time; sys.path.insert(0,'/home/claude/s60')
from s60hull import hull, series60, occ_backend as o
def nat(cb,L=107.5):
    e,p,r=series60.natural_lengths(cb,L); return dict(CB=cb,BOW_LENGTH=e,PARALLEL_BODY_LENGTH=p,AFT_LENGTH=L-e-p)
cases={'ref':{}, 'ref_cruiser':{'STERN_TYPE':'cruiser'}, 'ref_bulb':{'BOW_TYPE':'bulbous'}, 'ref_bulb_cruiser':{'BOW_TYPE':'bulbous','STERN_TYPE':'cruiser'},
 'cb60':nat(.60),'cb60c':dict(nat(.60),STERN_TYPE='cruiser'),'cb65':nat(.65),'cb70':nat(.70),'cb75':nat(.75),'cb80':nat(.80),'cb80c':dict(nat(.80),STERN_TYPE='cruiser',BOW_TYPE='bulbous'),
 'noflare':{'TOPSIDE_FLARE_DEG':0},'flare15':{'TOPSIDE_FLARE_DEG':15},'norake':{'STEM_RAKE':0,'FOREFOOT_RADIUS':0},'nosplit':{'SPLIT_SHELL_AT_SHOULDERS':False},
 'D12':{'D':12.0},'D75':{'D':7.3},'lcb':{'TARGET_LCB_PERCENT':2.0}}
for n,c in cases.items():
    if len(sys.argv)>1 and n not in sys.argv[1:]: continue
    t=time.time()
    try:
        m=hull.build_model(c)
        s,_=o.build_solid(m); r=o.check_solid(s)
        v,_=o.volume_properties(o.underwater(s,m.cfg['T']))
        print(f"{n:17s} cb={m.hydro['cb']:.5f} raw={m.raw_cb:.4f} lcb={m.hydro['lcb_percent']:+.2f} c=({m.shift[0]:+.3f},{m.shift[1]:+.3f}) occ_err={v/1e9-m.hydro['volume']:+.4f} ok={r['ok']} {'' if r['ok'] else r} {time.time()-t:.1f}s")
    except Exception as e:
        print(n,"FAIL",type(e).__name__,str(e)[:700])
