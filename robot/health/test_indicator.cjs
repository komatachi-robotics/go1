const assert = require('node:assert/strict')
const fs = require('node:fs')
const vm = require('node:vm')
const reader = fs.readFileSync(__dirname+'/indicator.html','utf8').split('<script>')[1].split('</script>')[0]
const {estimate, classify} = vm.runInNewContext(reader+';({estimate,classify})')
function frames(pattern) {
  return Array.from({length:61},(_,i)=>[i/10,...Array.from(pattern,c =>
    c==='1'||(c==='F' && i%10<5) ? 100 : 0)])
}
for(const [i,p] of ['F000','1000','1F00','1100','11F0','1110','111F','1111'].entries()){
  assert.equal(classify(frames(p)),p)
  assert.equal(estimate(p),i*12.5+'–'+(i+1)*12.5+'%')
}
for(const p of ['0000','0111','1FF0','1010','F111','']) assert.equal(estimate(p),null)
for(const f of [[],frames('1000').slice(0,40),frames('1111').filter((_,i)=>i<20||i>30),
  frames('1000').map(r=>[r[0],40,0,0,0]),frames('1000').map(r=>[0,...r.slice(1)]),
  frames('1000').map(r=>[r[0],r[0]<3?100:0,0,0,0])]) assert.equal(classify(f),null)
console.log('Eight indicator ranges and invalid observations passed')

// Exercise camera lifecycle without opening any real media device.
async function captureTest(){
  const elements={}
  function element(){
    return {dataset:{},children:[],click(){this.onclick()},append(x){this.children.push(x)},pause(){},
            getContext(){return {}},play:async()=>{}}
  }
  const doc={getElementById:id=>elements[id]??=element(),createElement:element,
             querySelector:element,addEventListener(){}}
  let stopped=0, timer, urls=0, resolveCamera
  const stream={getTracks:()=>[{stop(){stopped++}}]}
  class Recorder{
    start(){this.state='recording'}
    stop(){
      this.state='inactive'
      queueMicrotask(()=>{this.ondataavailable({data:new Blob(['clip'])}); this.onstop()})
    }
  }
  const env={estimate,classify,document:doc,window:{MediaRecorder:Recorder,addEventListener(){}},MediaRecorder:Recorder,
    navigator:{mediaDevices:{getUserMedia:opts=>{
      assert.equal(opts.audio,false)
      return new Promise(resolve=>resolveCamera=resolve)
    }}},URL:{createObjectURL(){urls++;return 'blob:test'},revokeObjectURL(){}},
    Blob,clearTimeout(){},setTimeout(fn,ms){assert.equal(ms,8000);timer=fn}}
  const code=fs.readFileSync(__dirname+'/indicator.html','utf8').split('<script>')[2].split('</script>')[0]
  vm.runInNewContext(code,env)
  let started=elements.record.onclick()
  elements.cancel.onclick()
  resolveCamera(stream)
  await started
  assert.equal(stopped,1)
  started=elements.record.onclick()
  resolveCamera(stream)
  await started
  elements.cancel.onclick()
  await Promise.resolve()
  assert.equal(stopped,2)
  assert.equal(urls,0)
  started=elements.record.onclick()
  resolveCamera(stream)
  await started
  timer()
  await Promise.resolve()
  assert.equal(stopped,3)
  assert.equal(urls,1)
  assert.equal(elements.preview.srcObject,null)
  console.log('Offline camera capture and cancellation passed')
}
captureTest().catch(err=>{console.error(err);process.exitCode=1})
