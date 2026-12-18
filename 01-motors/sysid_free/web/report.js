'use strict'
const $ = id => document.getElementById(id)
const {records, result, frequency} = JSON.parse($('payload').textContent)
$('payload').remove()
const make = (tag, parent, text, cls) => {
  const e = document.createElement(tag)
  if (text != null) e.textContent = text
  if (cls) e.className = cls
  parent.append(e)
  return e
}
const fmt = (v, n=5) => !Number.isFinite(v) ? '—' : String(+v.toPrecision(n))
const blue='#3365cf', teal='#00867a', amber='#d17a19', plum='#8158b9', red='#d74e60'
const models = {raw:'原始先验', N2:'惯量与阻尼 × N²', Jonly:'惯量 × N²', fitted:'拟合'}
const modes = {step:'阶跃', validation:'验证', check:'幅值验证', probe:'探测'}
const tabs = {time:'时域曲线', delay:'延迟搜索', freq:'扫频响应', review:'质量与误差'}
const menu = $('trial')
let view='time', index=0, charts=[], full, range, axis, pinned=null, drag=null
const record = () => records[index]
const sweep = i => frequency.filter(r => r.file===result?.trials[i]?.file)
const source = result?.source || record()?.source
$('source').textContent = {synthetic:'模拟数据', design:'波形预览', hardware:'现场采集'}[source] || '来源待核对'
$('source').classList.toggle('live',source==='hardware')
$('heading').textContent = result ? '空载辨识报告' : '采集与波形复核'
$('motor').textContent = result?.motor || record()?.motor || '电机'
document.title = $('motor').textContent+' · '+$('heading').textContent
$('joint').textContent = result?.joint || ''
$('engine').textContent = [result?.device, result ? records.length+' 条记录' : '',
  result?.timing?.search_s!=null ? '搜索 '+fmt(result.timing.search_s,3)+' s' : ''].filter(Boolean).join('  ·  ')
$('footer').textContent = source==='synthetic' ? '本页使用模拟记录。实机参数需用现场数据单独辨识。' :
  source==='design' ? '候选波形仅用于预览。' : '请结合原始串口日志和现场记录复核。'

function kpi(parent, name, value, unit) {
  const box=make('div',parent,null,'kpi')
  make('span',box,name)
  make('b',box,value)
  make('small',box,unit)
}
function qualityMetrics(parent, q) {
  kpi(parent,'发送频率',fmt(q.tx?.hz),'Hz')
  kpi(parent,'反馈频率',fmt(q.rx?.hz),'Hz')
  kpi(parent,'反馈间隔 P99',fmt(q.rx?.p99_ms),'ms')
  kpi(parent,'最大反馈间隔',fmt(q.rx?.max_ms),'ms')
  kpi(parent,'收发计数比',q.rx_tx_count_ratio==null?'—':fmt(q.rx_tx_count_ratio*100),'%')
}
function summary(){
  const box=$('summary')
  box.replaceChildren()
  box.hidden=source==='design'
  if(!result) return qualityMetrics(box,record()?.quality||{})
  const rms=result.trials.filter(t=>t.group==='V').map(t=>t.fitted.q_rmse_rad)
  kpi(box,'等效延迟',fmt(result.delay_ms),'ms')
  kpi(box,'有效惯量 J',fmt(result.effective_J_total,6),'kg·m²')
  kpi(box,'有效阻尼 b',fmt(result.effective_b,6),'N·m·s/rad')
  kpi(box,rms.length>1?'V 最大位置 RMSE':'V 位置 RMSE',rms.length?fmt(Math.max(...rms),4):'—','rad')
}
function review(){
  const box=$('review'), q=record()?.quality || {}
  box.replaceChildren()
  make('h3',box,'采集质量')
  make('p',box,q.eligible ? '自动检查通过' : q.reasons?.join('。') || '暂无质量结论')
  if(result){
    qualityMetrics(make('div',box,null,'stats'),q)
    const trial=result.trials[index]
    if(trial){
      make('h3',box,'当前实验的预测误差')
      const table=make('table',box), header=make('tr',table)
      for(const title of ['模型','位置 RMSE / rad','速度 RMSE / rad/s','位置误差 / 目标峰峰值']) make('th',header,title)
      for(const [key,name] of Object.entries(models)){
        const m=trial[key], row=make('tr',table,null,key==='fitted'?'best':'')
        for(const val of [name,fmt(m.q_rmse_rad,7),fmt(m.v_rmse_rad_s,7),
            m.q_nrmse_actual_pp==null?'—':fmt(m.q_nrmse_actual_pp*100)+' %']) make('td',row,val)
      }
    }
    make('h3',box,'拟合复核')
    const list=make('ul',box)
    for(const note of result.review_notes) make('li',list,note)
  }
  const details=make('details',box)
  make('summary',details,'查看完整质量记录')
  make('pre',details,JSON.stringify(q,null,2))
}
function timePanels(c){
  const panels=[
    ['角度','rad'],['角速度','rad/s'],['位置误差','rad'],
    ['收发间隔','ms'],['反馈力矩','N·m'],['温度','°C']
  ].map(([name,unit])=>({name,unit,lines:[]}))
  function add(panel,key,label,color,x=c.rx,extra={}){
    if(c[key]?.length) panels[panel].lines.push({label,color,x,y:c[key],...extra})
  }
  add(0,'target','指令',amber,c.tx,{step:true})
  if(source==='design'){
    add(1,'velocity','指令速度',teal)
    return panels.slice(0,2)
  }
  add(0,'observed','反馈',teal)
  add(1,'velocity','反馈',teal)
  for(const [i,key] of ['fitted','raw','N2','Jonly'].entries()){
    const style={off:i>0,dash:i===0}
    const color=[blue,red,plum,'#748599'][i]
    add(0,key,models[key],color,c.rx,style)
    add(1,key+'_v',models[key],color,c.rx,style)
  }
  add(2,'tracking','反馈 − 指令',teal)
  add(2,'residual','拟合 − 反馈',blue)
  add(3,'tx_gap','发送 TX',amber,c.tx?.slice(1))
  add(3,'rx_gap','反馈 RX',teal,c.rx?.slice(1))
  add(4,'tau','电机反馈',teal)
  add(5,'mos_C','驱动板',teal)
  add(5,'rotor_C','线圈',amber,c.rx,{dash:true})
  return panels
}
function modelPanels(rows){
  const delay=view==='delay'
  const x=rows.map(r=>delay?r.delay_ms:r.frequency_Hz)
  const line=(key,label,color,dash=false)=>({x,y:rows.map(r=>r[key]),label,color,dash})
  if(delay) return [
    {name:'训练误差',unit:'越低越好',wide:true,lines:[line('score','得分',teal)]},
    {name:'候选惯量 J',unit:'kg·m²',lines:[line('J','惯量',blue)]},
    {name:'候选阻尼 b',unit:'N·m·s/rad',lines:[line('b','阻尼',plum)]}
  ]
  return [
    {name:'幅频响应',unit:'dB',lines:[line('observed_gain_dB','反馈',teal),line('model_gain_dB','拟合',blue,true)]},
    {name:'相频响应',unit:'°',lines:[line('observed_phase_deg','反馈',teal),line('model_phase_deg','拟合',blue,true)]},
    {name:'增益偏差',unit:'dB',lines:[line('gain_error_dB','拟合 − 反馈',amber)]},
    {name:'相位偏差',unit:'°',lines:[line('phase_error_deg','相位差',plum)]}
  ]
}
function nameOf(r,i){
  return (i+1)+'  ·  '+r.group+' '+(modes[r.kind]||r.kind+' 扫频')+'  /  '+({fit:'训练',test:'独立验证',gate:'安全检查'}[r.split]||r.split)
}
function render(){
  charts=[]
  pinned=drag=null
  $('charts').replaceChildren()
  $('cursor').textContent=''
  const delay=view==='delay', freq=view==='freq', checks=view==='review'
  for(const btn of document.querySelectorAll('nav button')) btn.setAttribute('aria-pressed',btn.dataset.key===view)
  menu.replaceChildren()
  records.forEach((r,i)=>{if(!freq||sweep(i).length) menu.add(new Option(nameOf(r,i),i))})
  menu.value=String(index)
  if(menu.selectedIndex<0 && menu.length) {menu.selectedIndex=0;index=+menu.value}
  $('picker').hidden=delay || !menu.length
  $('review').hidden=!checks
  $('zoom').hidden=$('guide').hidden=checks
  const r=record(), c=r?.channels || {}, q=r?.quality || {}
  $('detail').textContent=source==='design'?'仅预览指令':delay ? result.solutions.length+' 个候选 · 最优 '+result.delay_ms+' ms · 只用训练数据' :
    freq ? sweep(index).length+' 个有效频率窗口' : c.rx?.length ? c.rx.length+' 帧反馈 · '+fmt(q.rx?.hz)+' Hz' : '无有效回包'
  $('warning').hidden=!q.reasons?.length
  $('warning').textContent=q.reasons?.join('。')||''
  summary()
  if(checks) return review()
  axis=delay?'ms':freq?'Hz':'s'
  const panels=view==='time'?timePanels(c):modelPanels(delay?result.solutions:sweep(index))
  const lines=panels.flatMap(p=>p.lines)
  if(!lines.length){
    $('zoom').hidden=$('guide').hidden=true
    make('article',$('charts'),'这条记录缺少可绘制的样本，请查看质量记录。','panel wide')
    return
  }
  full=[Math.min(...lines.map(l=>l.x[0])),Math.max(...lines.map(l=>l.x.at(-1)))]
  if(full[0]===full[1]) full=[full[0]-.5,full[1]+.5]
  range=full.slice()
  for(const panel of panels) addChart(panel)
  draw()
}

const clamp=(v,a,b)=>Math.max(a,Math.min(b,v))
function lower(x,t){
  let a=0,b=x.length
  while(a<b){const m=(a+b)>>1;if(x[m]<t)a=m+1;else b=m}
  return a
}
function sample(line,t){
  const {x,y,step}=line
  if(t<x[0] || (t>x.at(-1) && !step))return null
  let i=Math.min(x.length-1,lower(x,t))
  if(i && x[i]>t && (step || t-x[i-1]<x[i]-t))i--
  return {t:x[i],value:y[i]}
}
function addChart(panel){
  const card=make('article',$('charts'),null,'panel'+(panel.wide?' wide':''))
  const row=make('div',card,null,'row')
  make('h3',row,panel.name)
  make('small',row,panel.unit)
  make('span',row,null,'grow')
  const wide=make('button',row,null,'expand')
  wide.innerHTML='<svg width="17" height="17" viewBox="0 0 20 20" fill="none" stroke="currentColor" stroke-width="1.6"><path d="M3 8V3h5m4 0h5v5m0 4v5h-5m-4 0H3v-5"/></svg>'
  wide.title=panel.name+' · 切换大图'
  wide.setAttribute('aria-label',wide.title)
  wide.onclick=()=>{card.classList.toggle('wide');draw()}
  const legend=make('div',card,null,'legend')
  for(const line of panel.lines){
    const button=make('button',legend)
    const mark=make('i',button)
    mark.style.setProperty('--color',line.color)
    button.append(line.label)
    button.setAttribute('aria-pressed',!line.off)
    button.onclick=()=>{
      line.off=!line.off
      button.setAttribute('aria-pressed',!line.off)
      draw()
    }
  }
  const frame=make('div',card,null,'figure')
  const canvas=make('canvas',frame)
  canvas.setAttribute('aria-label',panel.name+'曲线')
  canvas.tabIndex=0
  const tip=make('div',frame,null,'tip')
  tip.hidden=true
  const chart={...panel,canvas,tip,base:document.createElement('canvas')}
  charts.push(chart)
  const time=e=>chart.toTime(e.clientX-canvas.getBoundingClientRect().left)
  canvas.onpointerdown=e=>{
    if(e.button!==0)return
    canvas.setPointerCapture(e.pointerId)
    drag={start:time(e),x:e.clientX}
    pinned=null
  }
  canvas.onpointermove=e=>{if(!pinned || drag)cursor(time(e),chart)}
  canvas.onpointerleave=()=>{if(!drag && !pinned)cursor(null)}
  canvas.onpointercancel=()=>{drag=null;cursor(null)}
  canvas.onpointerup=e=>{
    if(!drag)return
    const end=time(e), {start,x}=drag
    drag=null
    if(Math.abs(e.clientX-x)>6) setRange(Math.min(start,end),Math.max(start,end))
    else {pinned={t:end,chart};cursor(end,chart)}
  }
  canvas.ondblclick=reset
  canvas.onwheel=e=>{
    if(!e.ctrlKey)return
    e.preventDefault()
    zoom(e.deltaY>0?1.3:1/1.3,time(e))
  }
  canvas.onkeydown=e=>{
    if(!['ArrowLeft','ArrowRight','Home','+','-'].includes(e.key))return
    e.preventDefault()
    if(e.key==='Home')return reset()
    if(e.key==='+'||e.key==='-')return zoom(e.key==='+' ? .5 : 2)
    const x=chart.lines.find(l=>!l.off)?.x
    if(!x?.length)return
    const i=lower(x,pinned?.t??range[0])+(e.key==='ArrowRight'?1:-1)
    const t=clamp(x[clamp(i,0,x.length-1)],...range)
    pinned={t,chart}
    cursor(t,chart)
  }
}
function setRange(a,b){
  const min=view==='time' ? .0005 : view==='delay' ? .5 : (full[1]-full[0])/200
  const span=clamp(b-a,min,full[1]-full[0])
  const start=clamp(a,full[0],full[1]-span)
  range=[start,start+span]
  pinned=drag=null
  draw()
}
function reset(){setRange(...full)}
function zoom(factor,anchor=pinned?.t??(range[0]+range[1])/2){
  setRange(...range.map(v=>anchor+(v-anchor)*factor))
}
function stroke(ctx,x,y,x2,y2,color,dash=[]){
  ctx.beginPath();ctx.setLineDash(dash);ctx.strokeStyle=color;ctx.lineWidth=1
  ctx.moveTo(x,y);ctx.lineTo(x2,y2);ctx.stroke()
}
function dot(ctx,x,y,color,r=4){
  ctx.fillStyle=color;ctx.beginPath();ctx.arc(x,y,r,0,2*Math.PI);ctx.fill()
  ctx.setLineDash([]);ctx.strokeStyle='white';ctx.lineWidth=1.4;ctx.stroke()
}
// Prefer round tick steps and limit label widths at deep zoom.
function ticks(lo,hi,count){
  const raw=(hi-lo)/count, power=10**Math.floor(Math.log10(raw))
  const step=power*([1,2,2.5,5,10].find(v=>v>=raw/power) || 10)
  const start=Math.ceil(lo/step-1e-9)
  const values=[]
  for(let i=0;i<=count+1;i++){
    const v=(start+i)*step
    if(v>hi+step*1e-9)break
    values.push(+v.toPrecision(12))
  }
  return values
}
function plot(chart){
  const {canvas,base,lines}=chart
  const w=canvas.clientWidth, h=canvas.clientHeight, dpr=window.devicePixelRatio||1
  base.width=canvas.width=Math.round(w*dpr)
  base.height=canvas.height=Math.round(h*dpr)
  const ctx=base.getContext('2d')
  ctx.scale(dpr,dpr)
  const fontSize=clamp(Math.round(window.innerWidth/145),11,17)
  const [lo,hi]=range, l=6*fontSize, r=w-2*fontSize, top=fontSize+3, bottom=h-3*fontSize
  const X=t=>l+(t-lo)/(hi-lo)*(r-l)
  chart.toTime=x=>lo+clamp((x-l)/(r-l),0,1)*(hi-lo)
  let min=Infinity,max=-Infinity
  for(const line of lines){
    if(line.off)continue
    const {x,y}=line
    line.begin=Math.max(0,lower(x,lo)-1)
    line.end=Math.min(x.length,lower(x,hi)+1)
    for(let i=line.begin;i<line.end;i++){
      min=Math.min(min,y[i]);max=Math.max(max,y[i])
    }
  }
  const pad=max===min ? Math.max(Math.abs(max)*.04,.001) : (max-min)*.09
  min-=pad;max+=pad
  const Y=v=>bottom-(v-min)/(max-min)*(bottom-top)
  Object.assign(chart,{X,Y,l,r,top,bottom,dpr})
  ctx.fillStyle='#61758a';ctx.font=fontSize+'px ui-monospace, monospace'
  if(!Number.isFinite(min)){
    ctx.fillText(lines.length?'点击图例显示曲线':'该通道未记录',l,h/2)
    return
  }
  ctx.textAlign='right'
  for(const v of ticks(min,max,6)){
    const y=Y(v)
    stroke(ctx,l,y,r,y,v===0?'#c1ced9':'#e2e9ef')
    ctx.fillText(Math.abs(v)<.0001 && v!==0?v.toExponential(2):fmt(v,8),l-9,y+4,l-12)
  }
  ctx.textAlign='center'
  for(const t of ticks(lo,hi,Math.max(3,Math.floor((r-l)/(6*fontSize))))){
    const x=X(t)
    stroke(ctx,x,top,x,bottom,'#e6edf2',[3,4])
    ctx.fillText(fmt(t,9),Math.min(x,w-3*fontSize),h-9,5*fontSize)
  }
  ctx.fillText(axis,r,top-3)
  ctx.save()
  ctx.beginPath();ctx.rect(l-4,0,r-l+8,bottom+5);ctx.clip()
  for(const line of lines){
    if(line.off)continue
    const {x,y,begin,end,color}=line
    ctx.beginPath();ctx.strokeStyle=color;ctx.lineWidth=1.7;ctx.lineJoin='round'
    ctx.setLineDash(line.dash?[6,4]:[])
    for(let i=begin;i<end;i++){
      if(i===begin)ctx.moveTo(X(x[i]),Y(y[i]))
      else {
        if(line.step)ctx.lineTo(X(x[i]),Y(y[i-1]))
        ctx.lineTo(X(x[i]),Y(y[i]))
      }
    }
    if(line.step && x.at(-1)<hi)ctx.lineTo(r,Y(y.at(-1)))
    ctx.stroke()
    if(view!=='time'||end-begin<30){
      for(let i=begin;i<end;i++){
        const best=view==='delay' && x[i]===result.delay_ms
        dot(ctx,X(x[i]),Y(y[i]),best?amber:color,best?6:3.5)
      }
    }
  }
  ctx.restore()
}
function cursor(t,active){
  if(t!=null && view!=='time' && !drag && active.lines.length){
    const near=sample(active.lines[0],t)
    if(near && near.t>=range[0] && near.t<=range[1]) t=near.t
  }
  if(pinned && t!=null)pinned.t=t
  $('cursor').textContent=t==null?'':(pinned?'已固定  ':'')+fmt(t,7)+' '+axis
  for(const chart of charts){
    const {canvas,base,X,Y,top,bottom,tip,dpr,lines}=chart
    const ctx=canvas.getContext('2d')
    ctx.resetTransform();ctx.clearRect(0,0,canvas.width,canvas.height)
    ctx.drawImage(base,0,0);ctx.scale(dpr,dpr)
    tip.hidden=true
    if(t==null)continue
    const x=X(t)
    if(drag){
      ctx.fillStyle='#087e721e'
      ctx.fillRect(X(drag.start),top,x-X(drag.start),bottom-top)
    }
    stroke(ctx,x,top,x,bottom,'#647990',[4,3])
    const show=chart===active&&!drag
    if(show){tip.replaceChildren();make('strong',tip,fmt(t,7)+' '+axis)}
    for(const line of lines){
      if(line.off)continue
      const p=sample(line,t)
      if(!p)continue
      dot(ctx,line.step?x:X(p.t),Y(p.value),line.color)
      if(show){
        const row=make('div',tip)
        make('i',row).style.backgroundColor=line.color
        row.append(line.label)
        make('b',row,fmt(p.value,7))
      }
    }
    if(show && tip.children.length>1){
      tip.hidden=false
      tip.style.left=clamp(x+tip.offsetWidth+15<canvas.clientWidth?x+13:x-tip.offsetWidth-13,0,canvas.clientWidth-tip.offsetWidth)+'px'
    }
  }
}
function draw(){
  if(!charts.length)return
  $('range').textContent=fmt(range[0],7)+' – '+fmt(range[1],7)+' '+axis
  charts.forEach(plot)
  cursor(pinned?.t??null,pinned?.chart)
}
for(const [key,title] of Object.entries(tabs)){
  if(key==='freq'&&!frequency.length || key==='delay'&&!result?.solutions.length)continue
  const btn=make('button',document.querySelector('nav'),title)
  btn.dataset.key=key
  btn.onclick=()=>{view=key;render()}
}
menu.onchange=()=>{index=+menu.value;render()}
$('reset').onclick=reset
$('in').onclick=()=>zoom(.5)
$('out').onclick=()=>zoom(2)
window.addEventListener('keydown',e=>{if(e.key==='Escape'){pinned=drag=null;cursor(null)}})
window.addEventListener('resize',draw)
render()
