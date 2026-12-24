"""Step 2: features of running sound: noise, phrase, noise. Needs melspectrogram.onnx, embedding_model.onnx, and the noise of
the robot in psd_on.txt and psd_off.txt: "PSD [257 levels in dB, 0 to 8000 Hz]", controller running and not. Only the spectrum
is measured on the robot, no sound is stored.

  python features.py      writes g.npz
"""
import glob,os,sys,wave,zlib,numpy as np,onnxruntime as ort,multiprocessing as mp
PS=[10**(np.array(eval(open(f).read().split('PSD',1)[1]))/10) for f in('psd_on.txt','psd_off.txt')]
def noise(n,r):
    p=PS[r.integers(2)]*10**(r.normal(0,2,257)/10*0+np.interp(np.arange(257),np.linspace(0,256,9),r.normal(0,3,9))/10)
    m=n+1024; X=np.fft.rfft(r.normal(0,1,m)); x=np.fft.irfft(X*np.sqrt(np.interp(np.fft.rfftfreq(m,1/512)*1,np.arange(257),p)),m)[:n]
    if r.random()<.5: # slow changes of loudness, as fans and motors do
        x=x*(1+.4*np.sin(2*np.pi*r.uniform(.2,3)*np.arange(n)/16000+r.uniform(0,6)))
    return x/x.std()
def rd(p):
    if p.endswith('.wav'):
        w=wave.open(p); x=np.frombuffer(w.readframes(w.getnframes()),'<i2')/32768; 
    else:
        x=np.frombuffer(open(p,'rb').read(),'<i2')/32768; n=len(x)*2//3; x=np.interp(np.arange(n)*1.5,np.arange(len(x)),np.convolve(x,np.hanning(5)/np.hanning(5).sum(),'same'))
    a=np.where(np.abs(x)>.03*np.abs(x).max())[0]; return x[a[0]:a[-1]+1] if len(a) else x[:1]
N=32000
def room(x,r):
    n=int(16000*r.uniform(.05,.35)); h=r.normal(0,1,n)*np.exp(-np.arange(n)/(n/5)); h*=r.uniform(.02,.25)/np.sqrt((h**2).sum()); h[0]+=1
    return np.convolve(x,h)[:len(x)+n//2]
def init():
    global M,E; so=ort.SessionOptions(); so.intra_op_num_threads=1; M=ort.InferenceSession('melspectrogram.onnx',so); E=ort.InferenceSession('embedding_model.onnx',so)
def voice(p): return os.path.basename(p).split('_')[1] if p.startswith('say') else '_'.join(os.path.basename(p).split('_')[1:3])
def seq(b):
    m=M.run(None,{'input':(np.clip(b,-1,1)*32767).astype('f4')})[0].squeeze(1)/10+2
    w=np.stack([m[:,i:i+76] for i in range(0,m.shape[1]-75,8)],1); s=w.shape
    return E.run(None,{'input_1':w.reshape(-1,76,32,1).astype('f4')})[0].reshape(s[0],s[1],96)
def job(a):
    p,n=a; r=np.random.default_rng(zlib.crc32(p.encode())+1); k=os.path.basename(p)[0]; x0=rd(p)[:16000*9]; X=[];Y=[]; L=36800+int(len(x0)*1.07)+6000
    for _ in range(n):
        x=room(x0,r); body=len(x0); t=r.uniform(.94,1.06); x=np.interp(np.arange(0,len(x)-1,t),np.arange(len(x)),x); end=int(body/t); a0=x[np.abs(x)>.05*np.abs(x).max()].std()+1e-9
        st=int(r.integers(20000,24000)); o=np.zeros(L); m=min(len(x),L-st); o[st:st+m]=x[:m]; X.append((o/a0*10**(r.uniform(-5,18)/20)+noise(L,r))*10**(r.uniform(-50,-36)/20)); Y.append((st+end)/16000)
    e=seq(np.stack(X)).astype('f4'); T=e.shape[1]-15; tm=((np.arange(T)+15)*8+76)*.01  # end time of each window
    lab=np.zeros((n,T),'i1')
    if k in 'ps':
        c={'p':1,'s':2}[k]
        for i in range(n):
            d=tm-Y[i]; lab[i][(d>-.35)&(d<=.0)]=3+c; lab[i][(d>0)&(d<=.4)]=c; lab[i][(d>.4)&(d<=.75)]=3+c   # 4,5: do not care for the own phrase
    return e,lab,np.array([voice(p)]*n)
if __name__=='__main__':
    P=sorted(glob.glob('tts/*.pcm')+glob.glob('say/*.wav')); J=[(p,{'p':10,'s':10,'n':4,'l':4}[os.path.basename(p)[0]]) for p in P]
    with mp.get_context('spawn').Pool(12,init) as pool: R=pool.map(job,J,chunksize=4)
    e=[];y=[];s=[];v=[];o=0
    for a,l,w in R:
        n,T=a.shape[:2]; e.append(a.reshape(-1,96)); y.append(l.ravel()); s.append((o+np.arange(n)[:,None]*T+np.arange(l.shape[1])).ravel()); v.append(np.repeat(w,l.shape[1])); o+=n*T
    np.savez('g.npz',e=np.concatenate(e),y=np.concatenate(y),s=np.concatenate(s),v=np.concatenate(v)); print(len(P),'clips',o,'steps examples')
