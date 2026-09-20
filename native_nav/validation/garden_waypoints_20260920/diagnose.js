// 只读复核真实导出。有限地面格的 null 顶面按 core.cpp 初始化规则恢复为正无穷。
const fs = require('node:fs');
const path = require('node:path');
const source = 'C:/Windows/TEMP/pcdnav-8zBNZM';
const m = JSON.parse(fs.readFileSync(path.join(source, 'meta.json'), 'utf8'));
const region = fs.readFileSync(path.join(source, 'region.raw'));
const lethal = fs.readFileSync(path.join(source, 'lethal.raw'));
const mask = fs.readFileSync(path.join(source, 'layer_mask.raw'));
const pts = [[77.85074159221878,-5.446313140108089],[73.28703253543293,-0.41529691111753664],[67.14963070044503,-1.5158317112092163],[26.70572630065317,-32.488025370932206],[14.588291908497624,-24.46984325597853]];
const names = ['空闲','致命','低障','高空','膨胀','未知','地形超限','待定高度占据'];
const cell = (x,y) => [Math.floor((y-m.origin_y)/m.resolution), Math.floor((x-m.origin_x)/m.resolution)];
const world = (r,c) => [m.origin_x+(c+.5)*m.resolution,m.origin_y+(r+.5)*m.resolution];
function check(x,y,yaw,details=false) {
  const [r,c] = cell(x,y), id=r*m.cols+c;
  if (r<0||c<0||r>=m.rows||c>=m.cols||m.ground_z[id]===null) return {ok:false,reason:'中心无地面',bad:[]};
  const cos=Math.cos(yaw),sin=Math.sin(yaw),hl=1.2,hw=.7,half=m.resolution/2;
  const ex=Math.abs(cos)*hl+Math.abs(sin)*hw, ey=Math.abs(sin)*hl+Math.abs(cos)*hw;
  const axis=half*(Math.abs(cos)+Math.abs(sin));
  const [r0,c0]=cell(x-ex-1e-10,y-ey-1e-10),[r1,c1]=cell(x+ex+1e-10,y+ey+1e-10);
  const top=m.ground_z[id]+m.vehicle_height+m.headroom;
  const bad=[];
  for(let rr=r0;rr<=r1;rr++) for(let cc=c0;cc<=c1;cc++) {
    const [cx,cy]=world(rr,cc),dx=cx-x,dy=cy-y;
    if(Math.abs(dx)>ex+half||Math.abs(dy)>ey+half||Math.abs(dx*cos+dy*sin)>hl+axis||Math.abs(-dx*sin+dy*cos)>hw+axis)continue;
    const k=rr*m.cols+cc, reg=region[k];
    let reason='';
    if(rr<0||cc<0||rr>=m.rows||cc>=m.cols)reason='地图外';
    else if([1,2,5,6].includes(reg)||lethal[k]||m.ground_z[k]===null)reason=names[reg];
    else if(m.ceiling_z[k]!==null&&m.ceiling_z[k]<top-1e-9)reason='净空不足';
    if(reason){if(!details)return {ok:false};bad.push({x:cx,y:cy,row:rr,col:cc,reason,region:reg,ground:m.ground_z[k],ceiling:m.ceiling_z[k],mask:mask[k]});}
  }
  return {ok:bad.length===0,top,bad};
}
function scan(p,yaws,distance=2) {
  const [r,c]=cell(...p),n=Math.ceil(distance/m.resolution);
  const valid=[];
  for(let dr=-n;dr<=n;dr++)for(let dc=-n;dc<=n;dc++) {
    const [x,y]=world(r+dr,c+dc),d=Math.hypot(x-p[0],y-p[1]);
    if(d>distance+1e-9)continue;
    for(const yaw of yaws)if(check(x,y,yaw).ok)valid.push({x,y,yaw,distance:d});
  }
  valid.sort((a,b)=>a.distance-b.distance);
  return {count:valid.length,nearest:valid.slice(0,5)};
}
const reports=pts.map((p,i)=>{
  const target=i+1<pts.length?pts[i+1]:p,from=i+1<pts.length?p:pts[i-1];
  const yaw=Math.atan2(target[1]-from[1],target[0]-from[0]);
  const direct=check(...p,yaw,true),fixed=scan(p,[yaw]);
  const yaws=Array.from({length:72},(_,k)=>k*2*Math.PI/72);
  const exactFreeYaws=yaws.filter(a=>check(...p,a).ok);
  const allYaws=scan(p,yaws);
  const [r,c]=cell(...p),id=r*m.cols+c;
  return {index:i+1,requested:p,yaw,yawDegrees:yaw*180/Math.PI,center:{region:region[id],ground:m.ground_z[id],ceiling:m.ceiling_z[id],lethal:lethal[id]},direct,fixed,exactFreeYaws,allYaws};
});
const result={source,vehicle:{length:2,width:1,height:m.vehicle_height,headroom:m.headroom,margin:.2},reports};
fs.writeFileSync(path.join(__dirname,'diagnosis.json'),JSON.stringify(result,null,2));
if(require.main===module)console.log(JSON.stringify(reports.map(p=>({index:p.index,requested:p.requested,yawDegrees:p.yawDegrees,center:p.center,directBlocked:p.direct.bad,validFixed:p.fixed.count,exactFreeYaws:p.exactFreeYaws.length,validAnyYaw:p.allYaws.count,nearest:p.allYaws.nearest[0]})),null,2));
module.exports={m,region,mask,pts,reports,world,cell};
