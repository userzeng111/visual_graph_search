// 基于真实导出绘制第三路径点的足迹诊断图，不改代价地图数据。
const fs=require('node:fs');
const path=require('node:path');
const {m,region,pts,reports,world,cell}=require('./diagnose');
const p=pts[2],report=reports[2],alternative=report.allYaws.nearest[0];
const colors=['#46be73','#ee4e46','#f5a336','#b466eb','#ebcf48','#3e4652','#d24bbe','#bcc6d4'];
function panel(left,title,pose,bad){
  const scale=70,size=490,xmin=p[0]-3.5,ymax=p[1]+3.5;
  const xy=(x,y)=>[left+(x-xmin)*scale,130+(ymax-y)*scale];
  let s=`<text x="${left}" y="85" font-size="18" fill="#fff">${title}</text>`;
  const [r0,c0]=cell(xmin,ymax-7),[r1,c1]=cell(xmin+7,ymax);
  for(let r=r0;r<=r1;r++)for(let c=c0;c<=c1;c++){
    const [x,y]=world(r,c),[sx,sy]=xy(x-m.resolution/2,y+m.resolution/2);
    s+=`<rect x="${sx}" y="${sy}" width="${m.resolution*scale+.1}" height="${m.resolution*scale+.1}" fill="${colors[region[r*m.cols+c]]}"/>`;
  }
  const [px,py]=xy(...p);
  s+=`<circle cx="${px}" cy="${py}" r="140" fill="none" stroke="#e6e9ef" stroke-width="1" stroke-dasharray="5 5"/>`;
  const cos=Math.cos(pose.yaw),sin=Math.sin(pose.yaw);
  const poly=[[-1.2,-.7],[1.2,-.7],[1.2,.7],[-1.2,.7]].map(([x,y])=>xy(pose.x+x*cos-y*sin,pose.y+x*sin+y*cos).join(',')).join(' ');
  s+=`<polygon points="${poly}" fill="#12151a" fill-opacity=".15" stroke="#fff" stroke-width="3"/>`;
  const [sx,sy]=xy(pose.x,pose.y),[ex,ey]=xy(pose.x+cos,pose.y+sin);
  s+=`<line x1="${sx}" y1="${sy}" x2="${ex}" y2="${ey}" stroke="#243b91" stroke-width="4" marker-end="url(#arrow)"/><circle cx="${px}" cy="${py}" r="5" fill="#12253b" stroke="white" stroke-width="2"/>`;
  for(const b of bad){const [x,y]=xy(b.x,b.y);s+=`<circle cx="${x}" cy="${y}" r="10" fill="none" stroke="#e51429" stroke-width="3"/>`;}
  return s+`<text x="${left}" y="655" font-size="14" fill="#cbd7e6">${bad.length?'红圈：当前足迹相交的 3 个低障格':'同一张地图，平移约 0.56m 并调整方向后的可用位姿'}</text>`;
}
const svg=`<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="725"><defs><marker id="arrow" markerWidth="6" markerHeight="6" refX="5" refY="3" orient="auto"><path d="M0,0 L6,3 L0,6" fill="#243b91"/></marker></defs><rect width="1120" height="725" fill="#12151a"/><g font-family="Microsoft YaHei,sans-serif"><text x="25" y="34" font-size="21" fill="white">garden · 中间点 2（第 3 个路径点）的车辆足迹诊断</text><text x="25" y="57" font-size="13" fill="#b5c3d3">原始位置 (67.149631, -1.515832) · 白框 2.4×1.4m（含余量）· 虚线为 2m 吸附范围</text>${panel(35,'当前推断方向 −142.55°：被低障格阻挡',{x:p[0],y:p[1],yaw:report.yaw},report.direct.bad)}${panel(595,'替代方向 160°：附近存在可放置位姿',alternative,[])}<text x="25" y="700" font-size="14" fill="#b5c3d3">绿：空闲　橙：低障　红：致命　紫：高空　浅灰：待定高度　深灰：未知。此图仅验证位姿，不证明整条路径可达。</text></g></svg>`;
fs.writeFileSync(path.join(__dirname,'waypoint3_footprint.svg'),svg);
console.log('已生成真实地图车辆足迹对照图');
