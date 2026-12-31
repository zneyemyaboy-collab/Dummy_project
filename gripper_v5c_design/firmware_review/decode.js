// Pure text decoder. No CAN/USB calls, no device writes, no form submission.
'use strict';
function mixedWord(a){return a.reduce((n,x)=>n*256+x,0)}
function signedWord(a){const u=mixedWord(a),max=2**(8*a.length);return u>=max/2?u-max:u}
function hex(n,len=2){return n.toString(16).toUpperCase().padStart(len,'0')}
function frame(line,id){
 let a=line.trim().replace(/[,，]/g,' ').split(/\s+/).map(x=>x.replace(/^0x/i,''))
 if(a.length===1&&/^(?:[0-9a-f]{2}){2,8}$/i.test(a[0]))a=a[0].match(/../g)
 if(!a.every(x=>/^[0-9a-f]{2}$/i.test(x)))throw Error('每个字节应为两位十六进制数，不要粘贴帧 ID、DLC 或时间。')
 const data=a.map(x=>parseInt(x,16)),code=data[0],n=data.length
 const choices={0x40:[6,7],0x31:[8],0x38:[6],0x83:[4],0x98:[6],0x32:[4],0x3a:[3],0x3e:[3],0xf1:[3]}
 if(!(code in choices))throw Error('本工具不解析此类回包。请核对是否粘贴了发送帧。')
 if(n>8||n<3)throw Error('字节数不符合标准 CAN 应答。')
 let crc=(id+data.slice(0,-1).reduce((a,b)=>a+b,0))&255
 if(data[n-1]!==crc)throw Error('累加校验不符，请检查帧 ID、校验模式与字节次序。')
 const v=data.slice(1,-1)
 if(n===4&&v[0]===255&&v[1]===255)throw Error('0x'+hex(code)+' 返回 FF FF，不能当作有效测量。')
 if(!choices[code].includes(n))throw Error('0x'+hex(code)+' 长度不符，当前解析要求 '+choices[code].join(' 或 ')+' 字节。')
 const r={code,raw:a.map(x=>x.toUpperCase()).join(' '),issue:[],text:''}
 if(code===0x40){
  r.hw=v[0]&15;r.cal=v[0]>>4;r.boot=v.at(-1);r.version=v.slice(1,-1).map(x=>hex(x)).join(' ')
  if(r.hw!==6)r.issue.push('硬件号不属于 28D CAN')
  if(r.cal!==1)r.issue.push('未确认完成编码器校准')
  if(n===6){
    r.blockBytes=v.slice(1).map(x=>hex(x)).join(' '); delete r.boot;delete r.version;
    r.issue.push('六字节 0x40 可能只有三个版本字节，不能确认引导版本。')
    r.text='硬件号 '+r.hw+' / 校准标志 '+r.cal+' / 未分配原始字段 '+r.blockBytes;return r;
  }
  if(r.boot!==0x20)r.issue.push('没有匹配 CAN 引导标志')
  r.text='硬件号 '+r.hw+' / 固件原始字节 '+r.version+' / 引导 0x'+hex(r.boot)+' / 校准标志 '+r.cal
 }else if(code===0x31){
  r.count=signedWord(v);r.rawAngle=(r.count%16384+16384)%16384
  if(Math.abs(r.count)>2000000)r.issue.push('超出本项目累计计数范围')
  r.text='累计 '+r.count+' / 单圈 '+r.rawAngle+' / '+(r.rawAngle*360/16384).toFixed(3)+'°'
 }else if(code===0x38){
  r.mv=mixedWord(v.slice(0,2));r.ma=mixedWord(v.slice(2));r.text=(r.mv/1000).toFixed(3)+' V / 驱动回读 '+r.ma+' mA'
  if(r.mv<12000||r.mv>24000)r.issue.push('超出项目预检范围，请核对测点和量纲')
  if(r.ma===65535)r.issue.push('无效电流字段')
 }else if(code===0x83){
  r.setting=mixedWord(v);r.text='工作电流设定 '+r.setting+' mA，不能用作实时电流'
  if(r.setting<100||r.setting>1500)r.issue.push('超出项目预检范围')
 }else if(code===0x98){
  r.hb=mixedWord(v);r.text='心跳配置 '+r.hb+' ms，未证明实际停机'
  if(r.hb<120||r.hb>250)r.issue.push('不在项目拟定的 120 至 250 ms 区间')
 }else if(code===0x32){r.rpm=signedWord(v);r.text='速度回读 '+r.rpm+' rpm'}
 else if(code===0x3a||code===0x3e){r.text=(code===0x3a?'使能标志 ':'堵转标志 ')+v[0];if(v[0]!==0)r.issue.push('初始检查预期为零')}
 else {r.text='运行状态 '+v[0];if(v[0]!==1)r.issue.push('初始检查预期为停止')}
 return r
}
function evaluate(blocks,addr){
 const key=String(addr).trim().replace(/^0x/i,'')
 if(!/^[0-9a-f]{1,3}$/i.test(key)||parseInt(key,16)<1||parseInt(key,16)>2047)throw Error('请填写该组实际标准帧 ID，十六进制 001 至 7FF。')
 const id=parseInt(key,16),rows=[],warn=[]
 if(id===1)warn.push('0x001 与原臂广播使能 ID 重叠，保持隔离。')
 if(id!==0x3f0)warn.push('本组 ID 与工程预留的 0x3F0 不同。')
 if(blocks.join('').length>80000)throw Error('一次最多核对 8 万个字符。')
 for(let b=0;b<blocks.length;b++){
   for(let [idx,s] of blocks[b].split(/\r?\n/).entries()){
     if(!s.trim())continue
     try{rows.push({...frame(s,id),block:b,index:idx+1})}
     catch(e){rows.push({block:b,index:idx+1,error:e.message})}
   }
 }
 const valid=(r)=>!r.error&&!r.issue.length,ok=rows.filter(valid)
 const one=(key,which)=>ok.filter(r=>(r.block===which||which===null)&&Object.hasOwn(r,key)).map(r=>r[key])
 const identity=one('version',null),set1=one('setting',0),set2=one('setting',1),a=one('ma',0),b=one('ma',1),angles=one('count',null)
 const changes=new Set(angles).size>=2,sameSetting=set1.length>0&&set2.length>0&&new Set([...set1,...set2]).size===1
 let errors=rows.length-ok.length,median=x=>{let v=[...x].sort((q,p)=>q-p);return (v[Math.floor((v.length-1)/2)]+v[Math.floor(v.length/2)])/2}
 if(!identity.length)warn.push('缺少硬件号 6、已校准且 CAN 引导标志有效的 0x40。')
 if(new Set(identity).size>1)warn.push('存在不同固件字节，禁止混合判定。')
 if(!angles.length)warn.push('缺少 0x31 位置回读。')
 if(!one('hb',null).length)warn.push('缺少满足预检范围的 0x98 配置回读。')
 if(a.length+b.length===0)warn.push('缺少有效 0x38，调电流不等于能读电流。')
 else if(!a.length||!b.length)warn.push('缺少对照工况的电流数据。')
 if(!sameSetting)warn.push('两组均应提供同一设定的 0x83 配置回读。')
 if(errors)warn.push('有 '+errors+' 行需要复核，暂不作两组差异判断。')
 let delta=null;
 if(identity.length&&new Set(identity).size===1&&sameSetting&&a.length&&b.length&&!errors){
   delta=median(b)-median(a)
   if(delta===0)warn.push('两组中位数相同，未证明有负载分辨能力。')
   if(Math.min(a.length,b.length)<3)warn.push('样本过少，只按示例解码。')
   if(a.length>=3&&b.length>=3&&Math.max(...a)>=Math.min(...b)&&Math.max(...b)>=Math.min(...a))warn.push('两组区间重叠，不能据此设定接触阈值。')
 }
 if(!one('version',0).length||!one('version',1).length){delta=null;warn.push('两组应各自记录板型和固件。')}
 return {rows,id,warn,changes,delta,sameSetting,ticks:angles.length,errors,current:[a.length,b.length],board:identity.length,hardwareRelease:false}
}
if(typeof module!=='undefined')module.exports={frame,evaluate};
