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
