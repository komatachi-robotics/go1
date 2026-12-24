"""Step 1: voices that say the phrases and other things. SPEECH_KEY: key of DeepInfra (3000 short texts, a few cents).

  python voices.py        writes tts/. First letter of a file: p wake phrase, s stop phrase, n near miss, l sentences
"""
import os,json,urllib.request,concurrent.futures as cf,sys,time,collections
K=os.environ['SPEECH_KEY']
os.makedirs('tts',exist_ok=True)
A='af_heart af_alloy af_aoede af_bella af_jessica af_kore af_nicole af_nova af_river af_sarah af_sky am_adam am_echo am_eric am_fenrir am_liam am_michael am_onyx am_puck am_santa bf_alice bf_emma bf_isabella bf_lily bm_daniel bm_fable bm_george bm_lewis ef_dora em_alex em_santa ff_siwis hf_alpha hf_beta hm_omega hm_psi if_sara im_nicola jf_alpha jm_kumo pf_dora pm_alex pm_santa zf_xiaobei zm_yunxi'.split()
pos=['Hey Hermes','Hey, Hermes!','Hey Hermes.','Hey Hermess','Hay Hermez','Hey Her mess']
neg=['Hey Herman','Hey her','Hermes','Hey Siri','Hey harness','Hey, how are you?','Her message','Hey thermos','Hey Homer','The hermit is here','Hey, are we there yet?','Hey guys','Okay, here it is','Hey Hannah','Help me with this','Hey, hurry up']
stop=['Hermes, stop!','Hermes stop','Stop!','Stop.','Robot, stop!','Stop, stop!']
neg2=['Step','Top','Stock','It stops at the station','Shop','Start','Go','Hermes, what do you see?']
J=[(v,t,s,'p') for v in A for t in pos for s in (.85,1.,1.2)]+[(v,t,1.,'n') for v in A for t in neg]+[(v,t,s,'s') for v in A for t in stop for s in (.85,1.,1.2)]+[(v,t,1.,'n') for v in A for t in neg2]
T=["Can you hear me? I think I am speaking to the robot. Let us see if this works at all.","Hey, her message is here, he said the harvest starts on Monday and the men are helping her.","We should stop by the shop on the way home and buy some bread, milk and a few apples.","The dog is lying on the carpet. The battery is almost empty, so we have to charge it now.","I told Hermes to write the report, but the first version was not good enough for the customer.","Okay, here is the problem. It does not start, it only blinks red, and then it turns off again.","Hey, how are you? Hey, what is up? Hello, hi there, good morning, are you there?","Can you walk to the table, turn around, look at the window and come back to me, please?"]
J+=[(v,t,1.,'l') for v in A for t in T]
err=collections.Counter()
def go(a):
    i,(v,t,s,k)=a; f=f'tts/{k}_{v}_{i}.pcm'
    if os.path.exists(f): return
    for _ in range(3):
        try:
            r=urllib.request.urlopen(urllib.request.Request('https://api.deepinfra.com/v1/openai/audio/speech',json.dumps({'model':'hexgrad/Kokoro-82M','input':t,'voice':v,'speed':s,'response_format':'pcm'}).encode(),{'Authorization':'Bearer '+K,'Content-Type':'application/json'}),timeout=20).read()
            open(f,'wb').write(r); return
        except Exception as e: err[str(e)[:60]]+=1; time.sleep(1)
t=time.time()
with cf.ThreadPoolExecutor(24) as p: list(p.map(go,enumerate(J)))
print(len(J),'wanted',len(os.listdir('tts')),'made',round(time.time()-t),'s',err.most_common(3))
