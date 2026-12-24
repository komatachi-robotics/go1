"""Step 3: the phrase network. val.npy: validation_set_features.npy of huggingface.co/datasets/davidscripka/openwakeword_features.

  python train.py 300     seconds; writes wake.bin and wake_check.bin for models/. One voice in five is only for the test
"""
import numpy as np,torch,time,sys
torch.set_num_threads(10); torch.manual_seed(0); LIM=float(sys.argv[1]); out=''
d=np.load(out+'g.npz'); E=torch.tensor(d['e']); y=d['y']; s=d['s']; v=d['v']
V=sorted(set(v)); held=set(np.random.default_rng(3).permutation(V)[:len(V)//5]); te=np.isin(v,list(held)); clip=np.concatenate([[0],np.cumsum(np.diff(s)>1)])
val=torch.tensor(np.load('val.npy').astype('f4')); h=len(val)//2; bg,bt=val[:h],val[h:]; off=torch.arange(16); W=lambda b,i:b[i[:,None]+off]
sub=W(E,torch.tensor(np.random.default_rng(0).choice(s[~te],4000))); mu,sd=sub.mean((0,1)),sub.std((0,1))
class Net(torch.nn.Module):
    def __init__(s,c=96):
        super().__init__(); s.a=torch.nn.Linear(1536,c); s.n=torch.nn.LayerNorm(c); s.b=torch.nn.Linear(c,c); s.m=torch.nn.LayerNorm(c); s.o=torch.nn.Linear(c,2); s.register_buffer('mu',mu); s.register_buffer('sd',sd)
    def forward(s,x): x=((x-s.mu)/s.sd).flatten(1); return s.o(torch.relu(s.m(s.b(torch.nn.functional.dropout(torch.relu(s.n(s.a(x))),.3,s.training)))))
net=Net(); opt=torch.optim.AdamW(net.parameters(),1.5e-3,weight_decay=.02); g=[torch.tensor(np.where(~te&(y==k))[0]) for k in(1,2)]; neg=torch.tensor(np.where(~te&(y!=1)&(y!=2))[0]); St=torch.tensor(s); yt=torch.tensor(y.astype('i8'))
hard_n=neg[:1]; hard_b=torch.zeros(1,dtype=torch.long); i=0; T0=time.time()
def run(b,ix):
    net.eval()
    with torch.no_grad(): r=torch.cat([torch.sigmoid(net(W(b,ix[k:k+8192]))) for k in range(0,len(ix),8192)])
    net.train(); return r
while time.time()-T0<LIM:
    f=(time.time()-T0)/LIM; opt.param_groups[0]['lr']=1.5e-3*(.02+.98*.5*(1+np.cos(np.pi*f)))
    if i%400==399: # look for the worst mistakes and train on them more often
        q=neg[torch.randint(len(neg),(60000,))]; p=run(E,St[q]); l=yt[q]; p[l==4,0]=0; p[l==5,1]=0; hard_n=q[p.max(1)[0].topk(3000)[1]]
        q=torch.randint(len(bg)-16,(60000,)); hard_b=q[run(bg,q).max(1)[0].topk(2000)[1]]
    pick=lambda t,n:t[torch.randint(len(t),(n,))]
    ix=torch.cat([pick(g[0],300),pick(g[1],300),pick(neg,500),pick(hard_n,300)]); b=torch.cat([torch.randint(len(bg)-16,(400,)),pick(hard_b,250)])
    x=torch.cat([W(E,St[ix]),W(bg,b)]); l=torch.cat([yt[ix],torch.zeros(650,dtype=torch.long)]); x=x+torch.randn_like(x)*.12*sd
    t=torch.stack([l==1,l==2],1).float(); care=torch.stack([l!=4,l!=5],1).float()
    loss=(torch.nn.functional.binary_cross_entropy_with_logits(net(x),t,reduction='none')*care*torch.where(t==0,2.,1.)).mean(); opt.zero_grad(); loss.backward(); opt.step(); i+=1
net.eval(); ti=np.where(te)[0]; P=run(E,torch.tensor(s[ti])).numpy(); c=clip[ti]; yy=y[ti]; B=run(bt,torch.arange(len(bt)-16)).numpy(); hr=len(B)*.08/3600
def pair(z): r=z.copy(); r[1:]=np.minimum(z[1:],z[:-1]); return r
u,inv=np.unique(c,return_inverse=True); kind=np.zeros(len(u),int); np.maximum.at(kind,inv,np.where(yy>3,yy-3,yy)); best=np.zeros((len(u),2)); same=np.concatenate([[False],c[1:]==c[:-1]])
for k in(0,1): z=pair(P[:,k]); z[~same]=0; np.maximum.at(best[:,k],inv,z)
print(i,'steps;',len(u),'test clips, unseen voices;',round(hr,1),'h other sound')
for th in(.5,.7,.8,.9,.95):
    al=[]
    for k in(0,1):
        q=np.where(pair(B[:,k])>=th)[0]; al.append((0 if not len(q) else 1+(np.diff(q)>12).sum())/hr)
    print('at',th,*[f'| {n}: found {(best[kind==k+1,k]>=th).mean():.1%}, on the other phrase {(best[kind==2-k,k]>=th).mean():.1%}, on other speech in noise {(best[kind==0,k]>=th).mean():.1%}, false/h {al[k]:.1f}' for k,n in enumerate(('wake','stop'))],flush=True)
w=net.state_dict(); c=w['a.weight'].shape[0]
np.concatenate([np.array([c],'f4')]+[w[k].numpy().ravel() for k in('mu','sd','a.weight','a.bias','n.weight','n.bias','b.weight','b.bias','m.weight','m.bias','o.weight','o.bias')]).astype('<f4').tofile(out+'wake.bin')
np.concatenate([E[s[ti[0]]:s[ti[0]]+16].numpy().ravel(),P[0]]).astype('<f4').tofile(out+'wake_check.bin')
