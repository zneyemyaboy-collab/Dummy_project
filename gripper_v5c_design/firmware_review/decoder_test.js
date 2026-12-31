// Node-only protocol tests and local in-memory page checks; no network, ports or UI.
'use strict';
const fs=require('fs'),vm=require('vm'),assert=require('assert').strict;
const {frame,evaluate}=require('./decode.js');
let n=0;function ok(v){n++;assert.ok(v)}
function throws(f){n++;assert.throws(f)}
function seal(a,id=1){
 return a.concat([(a.reduce((u,v)=>u+v,id))&255]).map(x=>x.toString(16).padStart(2,'0')).join(' ')
}
const manual=['38 57 83 00 0A 1D','38 57 5D 01 8D 7B'];
ok(frame(manual[0],1).ma===10 && frame(manual[0],1).mv===22403);
ok(frame(manual[1],1).ma===397 && frame(manual[1],1).mv===22365);
for(const id of [1,2,123,255,256,0x3f0,0x7ff]){
 for(const tick of [-1999999,-32768,-16384,-16,-1,0,1,16383,16384,1999999]){
   let k=BigInt.asUintN(48,BigInt(tick));
   let field=Array.from({length:6},(_,j)=>Number(k>>BigInt(8*(5-j))&255n));
   let line=seal([49,...field],id),z=frame(line,id);
   ok(z.count===tick&&z.rawAngle===((tick%16384)+16384)%16384&&z.issue.length===0)
 }
 for(let m of [0,10,397,600,1500,3000,65534,65535]){
    let x=seal([0x38,0x55,0xcc,m>>8,m&255],id),z=frame(x,id);ok(z.ma===m&&z.mv===21964);
    ok((m===65535)===(z.issue.length>0))
    let b=Buffer.from(x.replaceAll(' ',''),'hex')
    for(let j=0;j<48;j++){
      let b2=Buffer.from(b);b2[j>>3]^=1<<(j%8);throws(()=>frame(b2.toString('hex'),id))
    }
 }
}
const ident=seal([0x40,0x16,1,0,9,0x20]),idbad=seal([0x40,0x12,1,0,9,0x20])
const cfg=seal([0x83,2,88]),heartbeat=seal([0x98,0,0,0,180]);
const pair=(m,cur=cfg)=>[ident,heartbeat,cur,seal([49,0,0,0,0,0,1]),...m.map(a=>seal([0x38,0x55,0xcc,a>>8,a&255]))].join('\n')
let a=pair([70,80,90]),b=pair([340,380,360])
for(let i=0;i<256;i++){
 const x=seal([0x40,0x16,1,0,i]),u=frame(x,1)
 ok(!Object.hasOwn(u,'boot')&&!Object.hasOwn(u,'version')&&u.issue.length>0)
 ok(u.blockBytes==='01 00 '+i.toString(16).padStart(2,'0').toUpperCase())
 ok(evaluate([a.replace(ident,x),b.replace(ident,x)],1).delta===null)
}
ok(frame(seal([0x38,0x5d,0xc0,1,0xf4],0x3f0),0x3f0).ma===500)
let result=evaluate([a,b],1)
ok(result.delta===280&&result.sameSetting&&result.hardwareRelease===false)
ok(evaluate([a,a],1).delta===0)
ok(evaluate([a,pair([350],seal([0x83,3,88]))],1).delta===null)
ok(evaluate([a,b.replace(ident,idbad)],1).delta===null)
ok(evaluate([a,manual[0]],1).delta===null)
ok(evaluate([a,b],1).warn.some(t=>t.includes('隔离')))
ok(frame(seal([0x40,0x06,1,0,9,0x20]),1).issue.length>0)
ok(frame(seal([0x40,0x16,1,0,9,0x10]),1).issue.length>0)
throws(()=>frame(seal([0x38,0xff,0xff]),1))
throws(()=>frame(seal([0x38,0x57,0x83,0x0A]),1))
throws(()=>evaluate([a,b],0))
throws(()=>evaluate([a,b],'800'))
const html=fs.readFileSync('28D-CAN回包核查.html','utf8')
const js=html.split('<script>')[1].split('</script>')[0]
ok(js.includes(fs.readFileSync('decode.js','utf8').trim()))
ok(!/\b(fetch|XMLHttpRequest|WebSocket|USBDevice|serialPort|navigator|sessionStorage|localStorage)\b/.test(js))
class Elem {
 constructor(){this.children=[];this.textContent='';this.value='';this.hidden=true}
 appendChild(x){this.children.push(x)}
 replaceChildren(){this.children=[]}
}
let dom={};for(const a of html.matchAll(/id="(\w+)"/g))dom[a[1]]=new Elem()
const document={getElementById:n=>dom[n],createElement:()=>new Elem()}
vm.runInNewContext(js,{document},{timeout:1500})
dom.demo.onclick();ok(dom.items.children.length===2)
ok(dom.items.children[0].children[2].textContent.includes('10 mA'))
ok(dom.items.children[1].children[2].textContent.includes('397 mA'))
dom.clear.onclick();ok(dom.table.hidden&&dom.items.children.length===0)
dom.first.value=a;dom.next.value=b;dom.first.oninput();dom.verify.onclick();ok(dom.result.textContent.includes('280.0 mA'))
dom.demo.onclick();ok(dom.first.value===a)
dom.next.value=b+'\n<script unsafe';dom.next.oninput();dom.verify.onclick();ok(dom.message.textContent.includes('复核 1 行'))
console.log('Offline decoder tests:',n)
fs.writeFileSync('decoder_checks.json',JSON.stringify({tests:n,transport:'none',mode:'offline text and DOM stub',hardware:false},null,2))
